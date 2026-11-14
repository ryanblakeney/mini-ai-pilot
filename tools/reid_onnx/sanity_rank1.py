import sys, os, glob, random, numpy as np, onnxruntime as ort
from PIL import Image
root = sys.argv[1]; model = sys.argv[2]
rng = random.Random(1)
q = sorted(glob.glob(os.path.join(root, "query", "*.jpg")))
g = [f for f in glob.glob(os.path.join(root, "bounding_box_test", "*.jpg")) if not os.path.basename(f).startswith(("-1", "0000"))]
qs = rng.sample(q, 150)
qids = {int(os.path.basename(f)[:4]) for f in qs}
gs = [f for f in g if int(os.path.basename(f)[:4]) in qids] + rng.sample(g, 1500)
gs = sorted(set(gs))
s = ort.InferenceSession(model, providers=["CPUExecutionProvider"])
M = np.array([0.485, 0.456, 0.406], np.float32); S = np.array([0.229, 0.224, 0.225], np.float32)
def emb(fs, mode):
    out = []
    for i in range(0, len(fs), 64):
        xs = []
        for f in fs[i:i+64]:
            a = np.asarray(Image.open(f).convert("RGB").resize((128, 256), Image.BILINEAR), np.float32) / 255.0
            if mode == "bgr": a = a[..., ::-1]
            a = (a - M) / S if mode != "nonorm" else a
            xs.append(a.transpose(2, 0, 1))
        e = s.run(None, {"images": np.stack(xs).astype(np.float32)})[0]
        out.append(e / (np.linalg.norm(e, axis=1, keepdims=True) + 1e-9))
    return np.concatenate(out)
def pid(f): return int(os.path.basename(f)[:4])
def cam(f): return int(os.path.basename(f)[6])
for mode in ("rgb",):
    Q = emb(qs, mode); Gm = emb(gs, mode)
    sim = Q @ Gm.T; hits = 0
    for i, f in enumerate(qs):
        order = np.argsort(-sim[i])
        for j in order:
            if pid(gs[j]) == pid(f) and cam(gs[j]) == cam(f): continue   # standard protocol: drop same-camera same-id
            hits += pid(gs[j]) == pid(f); break
    print(model, mode, "rank1", round(hits / len(qs), 3), flush=True)
