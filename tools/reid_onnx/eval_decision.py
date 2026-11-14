"""End-to-end check of the app's decision rule (TargetIdentity.pick) on Market-1501 TEST identities.
Target gallery = 4 crops from one camera. A 'track' = 3 consecutive crops of ONE person from other cameras.
Rule: every one of the 3 frames must score >= thr, beat the best bystander in view (K=2 others) by 0.05.
Reports how often the true person re-locks vs how often a stranger does, at full resolution and for small/far crops."""
import sys, os, glob, random, json, numpy as np, onnxruntime as ort
from PIL import Image
root, model = sys.argv[1], sys.argv[2]; rng = random.Random(0)
files = [f for f in glob.glob(os.path.join(root, "bounding_box_test", "*.jpg")) if not os.path.basename(f).startswith(("-1", "0000"))]
by = {}
for f in files:
    b = os.path.basename(f); by.setdefault(int(b[:4]), {}).setdefault(int(b[6]), []).append(f)
ids = [p for p, c in by.items() if len(c) >= 2 and sum(len(v) for k, v in c.items()) >= 8]; rng.shuffle(ids); ids = ids[:300]
plan = {}
for p in ids:
    cams = sorted(by[p]); c0 = max(cams, key=lambda c: len(by[p][c]))
    ret = [f for c in cams if c != c0 for f in by[p][c]]
    if len(ret) < 3: continue
    plan[p] = (rng.sample(by[p][c0], min(4, len(by[p][c0]))), rng.sample(ret, 3))
s = ort.InferenceSession(model, providers=["CPUExecutionProvider"])
M = np.array([0.485, 0.456, 0.406], np.float32); S = np.array([0.229, 0.224, 0.225], np.float32)
def emb(fs, small=None):
    out = []
    for i in range(0, len(fs), 64):
        xs = []
        for f in fs[i:i+64]:
            im = Image.open(f).convert("RGB")
            if small: im = im.resize((small // 2, small), Image.BILINEAR)       # person only `small` px tall in the 640x360 frame
            xs.append(((np.asarray(im.resize((128, 256), Image.BILINEAR), np.float32) / 255 - M) / S).transpose(2, 0, 1))
        e = s.run(None, {"images": np.stack(xs)})[0]; out.append(e / (np.linalg.norm(e, axis=1, keepdims=True) + 1e-9))
    return np.concatenate(out)
P = list(plan)
G = {p: emb(plan[p][0]) for p in P}
for small in (None, 64, 40):
    R = {p: emb(plan[p][1], small) for p in P}
    for thr in (0.70, 0.72, 0.75):
        ok = wrong = 0; n_imp = 0
        for p in P:
            others = [q for q in P if q != p]
            by2 = rng.sample(others, 2)
            sc = (G[p] @ R[p].T).max(0)                                   # true person's 3 frames
            bs = max((G[p] @ R[q].T).max() for q in by2)
            ok += bool((sc >= thr).all() and (sc >= bs + 0.05).all())
            for q in rng.sample(others, 20):                              # a stranger's 3-frame track, target absent
                si = (G[p] @ R[q].T).max(0); n_imp += 1
                wrong += bool((si >= thr).all())
        print(json.dumps({"crop_px_tall": small or "full(128)", "thr": thr, "true_relock_per_3_frames": round(ok / len(P), 3),
                          "stranger_locks": f"{wrong}/{n_imp}", "stranger_rate": round(wrong / n_imp, 4)}), flush=True)
