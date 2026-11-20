"""Phase 1 Task 1.2: export the FROZEN relative DA-V2-S (same weights as the shipped phone model, provenance_bench) to fixed-shape fp32 ONNX
at 448x252, 336x196, 280x168 (multiples of 14), input 'pixel_values', output 'predicted_depth' like the shipped file. Checks each against
the shipped int8 model at 448x252 (Pearson r of the disparity maps on a real flight frame)."""
import sys, os, numpy as np, torch, onnxruntime as ort, cv2
import types
if "torchvision" not in sys.modules:                      # same stub as depth2/export/export_onnx.py: dpt.py only imports Compose
    tv = types.ModuleType("torchvision"); tvt = types.ModuleType("torchvision.transforms")
    def _c(ts):
        def f(x):
            for t in ts: x = t(x)
            return x
        return f
    tvt.Compose = _c; tv.transforms = tvt; sys.modules["torchvision"] = tv; sys.modules["torchvision.transforms"] = tvt
PB = os.environ.get('DAV2_REPO_DIR', '/home/ryan/.hermes/plans/fpv-vision/camera-parity/provenance_bench')   # dir with repo/depth_anything_v2 + depth_anything_v2_vits.pth; sys.path.insert(0, PB + '/repo')
from depth_anything_v2.dpt import DepthAnythingV2
OUT = os.environ.get('OUT', os.path.dirname(os.path.abspath(__file__)))   # default: next to this script (tools/fetch_models.sh copies it into assets)
m = DepthAnythingV2(encoder='vits', features=64, out_channels=[48, 96, 192, 384]); m.load_state_dict(torch.load(PB + '/depth_anything_v2_vits.pth', map_location='cpu')); m.eval()
img = cv2.cvtColor(cv2.imread('/home/ryan/dji-relay-logs/flights/flight_20261118_160844/frame_1795039847303.jpg'), cv2.COLOR_BGR2RGB)
def prep(w, h):
    x = cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0
    x = (x - [0.485, 0.456, 0.406]) / [0.229, 0.224, 0.225]; return x.transpose(2, 0, 1)[None].astype(np.float32)
ship = ort.InferenceSession('/home/ryan/projects/dji-relay/.worktrees/ms2/app/src/main/assets/models/depth_anything_v2_small_q.onnx', providers=['CPUExecutionProvider'])
ref = ship.run(None, {'pixel_values': prep(448, 252)})[0].squeeze()
for w, h in ((448, 252), (336, 196), (280, 168)):
    p = f'{OUT}/dav2s_rel_{w}x{h}_fp32.onnx'; x = torch.from_numpy(prep(w, h))
    torch.onnx.export(m, x, p, input_names=['pixel_values'], output_names=['predicted_depth'], opset_version=17, dynamo=False)
    o = ort.InferenceSession(p, providers=['CPUExecutionProvider']).run(None, {'pixel_values': x.numpy()})[0].squeeze()
    o448 = cv2.resize(o, (ref.shape[1], ref.shape[0]), interpolation=cv2.INTER_LINEAR)
    r = float(np.corrcoef(o448.ravel(), ref.ravel())[0, 1])
    print(f'{w}x{h}: {os.path.getsize(p)/1e6:.1f} MB, output {o.shape}, Pearson r vs shipped int8@448 = {r:.4f}')
