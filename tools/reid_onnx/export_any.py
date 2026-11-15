"""Export a Torchreid OSNet checkpoint to ONNX (1x3x256x128 RGB ImageNet-normalised -> 512-d). Verifies ORT == PyTorch.
usage: export_any.py <module: osnet|osnet_ain> <factory: osnet_x1_0|osnet_x0_25|...> <weights> <out.onnx>"""
import sys, os, numpy as np, torch
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "dl"))
mod, fac, w, out = sys.argv[1:5]
m = getattr(__import__(mod), fac)(num_classes=1000, pretrained=False, loss="softmax")
# weights_only=True cannot load torchreid checkpoints (they embed non-tensor config objects; verified torch 2.15 on this file).
# Integrity of <w> is enforced by the sha256 pins in tools/fetch_models.sh — only feed this script files fetched through that script.
sd = torch.load(w, map_location="cpu", weights_only=False)
if isinstance(sd, dict) and "state_dict" in sd: sd = sd["state_dict"]
sd = {k[7:] if k.startswith("module.") else k: v for k, v in sd.items() if "classifier" not in k}
missing, unexpected = m.load_state_dict(sd, strict=False)
assert all(k.startswith("classifier") for k in missing), missing
assert not unexpected, unexpected
m.eval(); x = torch.randn(2, 3, 256, 128)
with torch.no_grad(): ref = m(x).numpy()
torch.onnx.export(m, x, out, input_names=["images"], output_names=["features"], opset_version=17,
                  dynamic_axes={"images": {0: "n"}, "features": {0: "n"}}, dynamo=False)
import onnxruntime as ort
got = ort.InferenceSession(out, providers=["CPUExecutionProvider"]).run(None, {"images": x.numpy()})[0]
print(out, got.shape, "max|diff|", float(np.abs(got - ref).max()), "bytes", os.path.getsize(out))
