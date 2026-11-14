# Person re-ID model for Drone Relay (0.12.0, 2026-11-13)

Why: on the bench the colour-histogram fingerprint re-locked onto four different people in 13 s.

- Model: OSNet x1.0 (Torchreid, MIT code). Weights `osnet_ms_d_c.pth.tar` (MSMT17 + DukeMTMC + CUHK03; research datasets, personal use only; sha256 53cb9f42...).
- `export_any.py` -> `osnet_x1_0_msdc.onnx` (8.7 MB, 1x3x256x128 RGB ImageNet-normalised -> 512-d), verified ONNX == PyTorch. `tools/fetch_models.sh` runs it.
- A third-party "OSNet-AIN" re-upload scored 16 % rank-1 on Market-1501 (broken conversion): always run `sanity_rank1.py` on new weights (this one: 82 %; x0.25 MSMT17: 69 %).
- `eval_market.py`: app-shaped test (gallery of 4 crops from one camera, person returns in another camera). Accepted true returns at a 1 % impostor rate: colour fingerprint 8.6 %, OSNet x0.25 63 %, OSNet x1.0 75 %.
- `eval_decision.py`: the full app rule (3 frames in a row >= 0.72, +0.05 over bystanders). Stranger locks 17/6000 (0.28 %); true re-lock 49 % per 3-frame attempt cross-camera (41 % when the person is 64 px tall, 28 % at 40 px). Same-camera returns should be easier; the app keeps trying every frame.
- Market-1501 lives in ~/datasets/reid (research licence, never commit or publish).
