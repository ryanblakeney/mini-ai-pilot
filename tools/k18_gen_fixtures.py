#!/usr/bin/env python3
"""k18_gen_fixtures.py — K-18 JVM parity fixtures (acceptance evidence, commit outputs).

Generates, deterministically (seed 20261130):

  app/src/test/resources/k18/parity_rows.csv      64 rows x 96 cols (93 stacked obs + 3 expected
                                                  action), %.9g, LF. Rows built EXACTLY like
                                                  export_v2_onnx.stack_frames from dataset_v2.npz,
                                                  scored with onnxruntime CPU on the shipped
                                                  follow_v2_policy.onnx.
  app/src/test/resources/k18/k18_meta.json        seed, row indices, ort version, model sha256.
  app/src/test/resources/k18/follow_v2_policy.onnx byte-identical copy so JVM tests are hermetic.
  app/src/test/resources/k18/occ_cloud.csv        the fixed synthetic 50-point cloud
                                                  (north,east columns, home-relative metres).
  app/src/test/resources/k18/occ_expected.csv     python golden values: polar_clearance raw +
                                                  prox transform + ray_clear at 12 test bearings,
                                                  computed by the FROZEN python code
                                                  (follow_pilot.polar_clearance / ray_clear / stop_v).

Run:  /home/ryan/.venvs/pilot/bin/python tools/k18_gen_fixtures.py
"""
import hashlib
import json
import math
import os
import shutil
import sys

import numpy as np
import onnxruntime as ort

sys.path.insert(0, "/home/ryan/.hermes/plans/fpv-vision/phase3")
import follow_pilot as fp  # frozen contract (read-only)

REPO = "/home/ryan/projects/dji-relay"
DATASET = "/home/ryan/.hermes/plans/fpv-vision/phase3/dataset_v2.npz"
MODEL = os.path.join(REPO, "app/src/main/assets/models/follow_v2_policy.onnx")
OUTDIR = os.path.join(REPO, "app/src/test/resources/k18")

OBS_DIM = 31
STACK = 3
SEED = 20261130
N_ROWS = 64

# --- exact copy of export_v2_onnx.stack_frames (which copies bc_train_v2.stack_frames) ---
def stack_frames(obs, ep_ids):
    X = np.zeros((len(obs), STACK * OBS_DIM), np.float32)
    for i in range(len(obs)):
        for k in range(STACK):
            j = i - (STACK - 1 - k)
            if j >= 0 and ep_ids[j] == ep_ids[i]:
                X[i, k * OBS_DIM:(k + 1) * OBS_DIM] = obs[j]
    return X


def gen_parity_rows():
    ds = np.load(DATASET)
    obs, ep_ids = ds["obs"], ds["ep_ids"]
    assert obs.shape == (45240, 31), obs.shape
    X = stack_frames(obs, ep_ids)
    # eligibility: episode (row) must have >= 3 rows in its own episode so all 3 stack frames are real
    # (a row at index i with i>=2 AND ep_ids[i]==ep_ids[i-1]==ep_ids[i-2] satisfies exactly that).
    elig = np.nonzero((np.arange(len(obs)) >= 2)
                      & (ep_ids >= 0))[0]
    elig = np.array([i for i in elig
                     if ep_ids[i] == ep_ids[i - 1] == ep_ids[i - 2]], dtype=np.int64)
    rng = np.random.default_rng(SEED)
    idx = np.sort(rng.choice(elig, size=N_ROWS, replace=False))

    so = ort.SessionOptions()
    so.intra_op_num_threads = 1
    so.inter_op_num_threads = 1
    sess = ort.InferenceSession(MODEL, so, providers=["CPUExecutionProvider"])
    rows = []
    for i in idx:
        a = sess.run(None, {"obs": X[i:i + 1]})[0][0]
        rows.append((X[i], a))

    with open(os.path.join(OUTDIR, "parity_rows.csv"), "w", newline="\n") as f:
        for x, a in rows:
            f.write(",".join("%.9g" % v for v in np.concatenate([x, a])) + "\n")

    sha = hashlib.sha256(open(MODEL, "rb").read()).hexdigest()
    meta = {
        "seed": SEED,
        "n_rows": N_ROWS,
        "indices": [int(i) for i in idx],
        "dataset": DATASET,
        "dataset_obs_shape": list(obs.shape),
        "stack_frames": "EXACT copy of export_v2_onnx.stack_frames (3-frame stack, zero-pad at episode starts)",
        "scorer": f"onnxruntime {ort.__version__}, CPUExecutionProvider, intra=1, batch [1,93]",
        "model": MODEL,
        "model_sha256": sha,
    }
    with open(os.path.join(OUTDIR, "k18_meta.json"), "w", newline="\n") as f:
        json.dump(meta, f, indent=1)
    shutil.copyfile(MODEL, os.path.join(OUTDIR, "follow_v2_policy.onnx"))
    assert hashlib.sha256(open(os.path.join(OUTDIR, "follow_v2_policy.onnx"), "rb").read()).hexdigest() == sha
    print(f"parity_rows: {len(rows)} rows, model sha {sha[:16]}...")


def gen_occ_fixture():
    """Fixed synthetic 50-point cloud + python goldens for polar binning and ray_clear.

    The cloud mimics what the depth mapper writes: CONFIRMED points only (Kotlin OccMap treats
    every stored point as confirmed; python's conf>=2 filter is satisfied by setting conf=2).
    Points live in a ring/cluster around the origin so binning edges and ties are exercised.
    """
    rng = np.random.default_rng(20261130)
    n = 50
    r = rng.uniform(0.8, 7.5, n)
    th = rng.uniform(-math.pi, math.pi, n)
    pts = np.stack([r * np.cos(th), r * np.sin(th),
                    np.full(n, 0.0), np.full(n, 2.0), np.full(n, 1.0)], axis=1)
    pos = np.zeros(2)
    for yaw_deg, tag in [(0.0, "yaw0"), (45.0, "yaw45"), (-100.0, "yawm100")]:
        yaw = math.radians(yaw_deg)
        clr = fp.polar_clearance(pts, pos, yaw)          # frozen python (conf>=2 satisfied)
        prox = 1.0 - np.clip(clr, 0.0, fp.BC_RCAP) / fp.BC_RCAP
        assert prox.shape == (24,)
        with open(os.path.join(OUTDIR, "occ_expected.csv"), "a", newline="\n") as f:
            f.write(tag + ",polar," + ",".join("%.9g" % v for v in clr) + "\n")
            f.write(tag + ",prox," + ",".join("%.9g" % v for v in prox) + "\n")
    bearings = [math.radians(d) for d in range(0, 360, 30)]
    with open(os.path.join(OUTDIR, "occ_expected.csv"), "a", newline="\n") as f:
        f.write("rayclear," + ",".join("%.9g" % fp.ray_clear(pts, pos, b) for b in bearings) + "\n")
        f.write("stopv," + ",".join("%.9g" % fp.stop_v(c) for c in
                [fp.ray_clear(pts, pos, b) for b in bearings]) + "\n")
    # stop_v golden edge cases the JVM test asserts against python-computed numbers:
    f2 = open(os.path.join(OUTDIR, "occ_expected.csv"), "a", newline="\n")
    f2.write("stopv_edge," + ",".join("%.9g" % fp.stop_v(c) for c in
             [0.0, 0.5, 0.764, 1.0, 2.0, 3.0, 5.0, 8.0, 9.0]) + "\n")
    f2.close()
    with open(os.path.join(OUTDIR, "occ_cloud.csv"), "w", newline="\n") as f:
        for p in pts:
            f.write("%.9g,%.9g\n" % (p[0], p[1]))
    print("occ fixture: 50 pts, 3 yaws + ray/stopv goldens")


if __name__ == "__main__":
    os.makedirs(OUTDIR, exist_ok=True)
    for junk in ("parity_rows.csv", "k18_meta.json", "follow_v2_policy.onnx",
                 "occ_cloud.csv", "occ_expected.csv"):
        p = os.path.join(OUTDIR, junk)
        if os.path.exists(p):
            os.remove(p)
    gen_parity_rows()
    gen_occ_fixture()
    print("OK ->", OUTDIR)
