"""Re-ID evaluation shaped like the Drone Relay problem (Claude Code 2026-11-13).
Market-1501 TEST split (identities never seen by the OSNet-AIN MS+D+C weights; research use only, kept out of git).
For each identity: TARGET GALLERY = up to G crops from ONE camera (what the app saw while following);
RETURNING = that person's crops from OTHER cameras (new view / light); IMPOSTORS = everyone else.
Score(candidate) = max cosine to the gallery. Reports, per method: same-person vs impostor score percentiles,
true-accept at fixed false-lock rates, and a 'crowd' test: target returns among K random bystanders - how often the
best-scoring candidate above threshold is the WRONG person (what Ryan saw), right person, or nobody (keeps searching).
Usage: python eval_market.py <market_dir> [n_ids]"""
import sys, os, random, glob, json, math
import numpy as np
from PIL import Image
import onnxruntime as ort

root = sys.argv[1]; n_ids = int(sys.argv[2]) if len(sys.argv) > 2 else 300
rng = random.Random(0)
files = [f for f in glob.glob(os.path.join(root, "bounding_box_test", "*.jpg")) if not os.path.basename(f).startswith(("-1", "0000"))]
by = {}
for f in files:
    b = os.path.basename(f); pid = int(b[:4]); cam = int(b[6])
    by.setdefault(pid, {}).setdefault(cam, []).append(f)
ids = [p for p, c in by.items() if len(c) >= 2]
rng.shuffle(ids); ids = ids[:n_ids]
G = 4
plan = []
for p in ids:
    cams = sorted(by[p]); c0 = max(cams, key=lambda c: len(by[p][c]))
    gal = rng.sample(by[p][c0], min(G, len(by[p][c0])))
    ret = [f for c in cams if c != c0 for f in by[p][c]]
    ret = rng.sample(ret, min(6, len(ret)))
    plan.append((p, gal, ret))
need = sorted({f for _, g, r in plan for f in g + r})
print(f"ids={len(plan)} images={len(need)}", flush=True)

MEAN = np.array([0.485, 0.456, 0.406], np.float32); STD = np.array([0.229, 0.224, 0.225], np.float32)
def load(f, w=128, h=256):
    im = Image.open(f).convert("RGB").resize((w, h), Image.BILINEAR)
    return ((np.asarray(im, np.float32) / 255.0 - MEAN) / STD).transpose(2, 0, 1)

def osnet(model):
    s = ort.InferenceSession(model, providers=["CPUExecutionProvider"])
    out = {}
    for i in range(0, len(need), 64):
        batch = need[i:i + 64]
        x = np.stack([load(f) for f in batch])
        e = s.run(None, {"images": x})[0]
        e /= np.linalg.norm(e, axis=1, keepdims=True) + 1e-9
        for f, v in zip(batch, e): out[f] = v
    return out

# ---- the app's current colour fingerprint (port of ReID.kt, mean-centred cosine) ----
CENTER = np.array([0.09307, 0.06436, 0.03141, 0.00923, 0.00797, 0.01137, 0.03458, 0.03844, 0.03204, 0.00423, 0.00315, 0.01110,
                   0.03996, 0.03265, 0.01198, 0.00416, 0.00210, 0.00332, 0.01691, 0.01557, 0.00132, 0.00026, 0.00035, 0.00236,
                   0.01162, 0.00594, 0.00298, 0.00108, 0.00657, 0.00303, 0.00348, 0.00952, 0.00010, 0.00004, 0.00001, 0.00281,
                   0.25323, 0.24818, 0.22973, 0.23256, 0.23241, 0.23280, 0.21501, 0.20889, 0.19924, 0.18815, 0.20476, 0.20097,
                   0.19689, 0.21515, 0.21080, 0.19982, 0.12212, -0.33244], np.float32)
def hist_embed(f):
    im = Image.open(f).convert("RGB"); W, H = im.size
    a = np.asarray(im.resize((32, 64), Image.NEAREST), np.float32) / 255.0
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    mx = a.max(2); mn = a.min(2); dd = mx - mn
    hue = np.zeros_like(mx)
    nz = dd > 1e-6
    rm = nz & (mx == r); gm = nz & (mx == g) & ~rm; bm = nz & ~rm & ~gm
    hue[rm] = (60 * (g - b)[rm] / dd[rm] + 360) % 360; hue[gm] = 60 * (b - r)[gm] / dd[gm] + 120; hue[bm] = 60 * (r - g)[bm] / dd[bm] + 240
    sat = np.where(mx < 0.08, 0, np.where(dd < 1e-6, 0, dd / np.maximum(mx, 1e-9)))
    ok = (mx >= 0.05) & (mx <= 0.98)
    hb = np.clip((hue / 30).astype(int), 0, 11) + 12 * np.clip((sat * 3).astype(int), 0, 2)
    hist = np.bincount(hb[ok], minlength=36).astype(np.float32); hist /= max(hist.sum(), 1)
    f_ = np.zeros(54, np.float32); f_[:36] = hist
    for k in range(4): f_[36 + k] = mx[k * 16:(k + 1) * 16].mean()
    for k in range(3):
        band = a[int(k * 64 / 3):int((k + 1) * 64 / 3)] if False else a[[y for y in range(64) if y * 3 // 64 == k]]
        f_[40 + 3 * k:43 + 3 * k] = band.reshape(-1, 3).mean(0)
    f_[49:52] = a.reshape(-1, 3).mean(0)
    lum = 0.299 * r + 0.587 * g + 0.114 * b; f_[52] = lum.std()
    f_[53] = np.clip((W / H) / 1.7 - 1, -1, 1)
    n = np.linalg.norm(f_)
    if n > 1e-9: f_ /= n
    v = f_ - CENTER
    return v / (np.linalg.norm(v) + 1e-9)

def evaluate(emb, name):
    same, imp = [], []
    gals = {p: np.stack([emb[f] for f in g]) for p, g, _ in plan}
    for p, g, r in plan:
        for f in r: same.append(float((gals[p] @ emb[f]).max()))
    allret = [(p, f) for p, _, r in plan for f in r]
    for p, g, _ in plan:
        for q, f in rng.sample(allret, 40):
            if q != p: imp.append(float((gals[p] @ emb[f]).max()))
    same = np.array(same); imp = np.array(imp)
    res = {"method": name, "same_n": len(same), "imp_n": len(imp),
           "same_p05_p50": [round(float(np.percentile(same, 5)), 3), round(float(np.percentile(same, 50)), 3)],
           "imp_p50_p99_p999": [round(float(np.percentile(imp, 50)), 3), round(float(np.percentile(imp, 99)), 3), round(float(np.percentile(imp, 99.9)), 3)]}
    for far in (0.01, 0.001):
        t = float(np.quantile(imp, 1 - far)); res[f"thr@FAR{far}"] = round(t, 3); res[f"TAR@FAR{far}"] = round(float((same >= t).mean()), 3)
    # crowd test: target returns with K bystanders in view (1 frame); decision = best candidate if >= thr AND margin over 2nd
    for K in (2, 5):
        for thr_key in ("thr@FAR0.01", "thr@FAR0.001"):
            thr = res[thr_key]; right = wrong = none = 0
            for p, g, r in plan:
                others = [x for x in plan if x[0] != p]
                for f in r[:3]:
                    cands = [(1, f)] + [(0, rng.choice(o[2])) for o in rng.sample(others, K)]
                    sc = sorted(((float((gals[p] @ emb[c]).max()), is_t) for is_t, c in cands), reverse=True)
                    if sc[0][0] >= thr and (sc[0][0] - sc[1][0]) >= 0.05:
                        if sc[0][1]: right += 1
                        else: wrong += 1
                    else: none += 1
            n = right + wrong + none
            res[f"crowd K={K} {thr_key}"] = {"right": round(right / n, 3), "WRONG": round(wrong / n, 3), "keeps_searching": round(none / n, 3)}
    print(json.dumps(res), flush=True)
    return res

out = []
print("embedding: colour fingerprint (current app)", flush=True)
out.append(evaluate({f: hist_embed(f) for f in need}, "colour fingerprint (app 0.11.0)"))
for m in ("osnet_x0_25_msmt17.onnx", "osnet_x1_0_msdc.onnx"):
    print("embedding:", m, flush=True)
    out.append(evaluate(osnet(m), m))
json.dump(out, open("eval_market_results.json", "w"), indent=1)
