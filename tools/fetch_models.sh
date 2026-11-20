#!/bin/bash
# Fetch the two free models the app bundles. Licenses: YOLOX (Apache-2.0, Megvii), Depth Anything V2 Small (Apache-2.0, ONNX build by onnx-community).
set -euo pipefail
cd "$(dirname "$0")/../app/src/main/assets/models"
curl -L -o yolox_nano.onnx https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx
curl -L -o depth_anything_v2_small_q.onnx https://huggingface.co/onnx-community/depth-anything-v2-small/resolve/main/onnx/model_quantized.onnx
# Person re-ID: OSNet x1.0 (Torchreid, MIT code; MS+D+C weights = MSMT17+DukeMTMC+CUHK03, research datasets -> personal use only).
# Needs python with torch + onnx + onnxruntime (sable: ~/.venvs/pilot). Exports + verifies ONNX == PyTorch.
( cd "$(dirname "$0")/reid_onnx" 2>/dev/null || cd ../../../../../tools/reid_onnx
  mkdir -p dl
  [ -f dl/osnet.py ] || curl -sSL -o dl/osnet.py https://raw.githubusercontent.com/KaiyangZhou/deep-person-reid/master/torchreid/models/osnet.py
  echo "c7c1c29187d6330f859c91da229271531920464c7011aec13842a086b2263cae  dl/osnet.py" | sha256sum -c - || { echo "CHECKSUM FAILED dl/osnet.py — upstream changed or file tampered; delete the dl/ copy and update the pin" >&2; exit 1; }
  [ -f dl/osnet_ms_d_c.pth.tar ] || curl -sSL -o dl/osnet_ms_d_c.pth.tar "https://huggingface.co/datasets/aveocr/Market-1501-v15.09.15.zip/resolve/main/osnet_ms_d_c.pth.tar"
  echo "53cb9f42394254105fcb1cc786f6c1b2fb1b06ef0c4cc1ea7112feaea2888515  dl/osnet_ms_d_c.pth.tar" | sha256sum -c - || { echo "CHECKSUM FAILED dl/osnet_ms_d_c.pth.tar — upstream changed or file tampered; delete the dl/ copy and update the pin" >&2; exit 1; }
  "${REID_PY:-$HOME/.venvs/pilot/bin/python}" export_any.py osnet osnet_x1_0 dl/osnet_ms_d_c.pth.tar osnet_x1_0_msdc.onnx
  cp osnet_x1_0_msdc.onnx ../../app/src/main/assets/models/ )
# 0.17.0 NPU depth: fp32 448x252 fixed-shape export of the SAME Depth Anything V2 Small weights (Apache-2.0, depth-anything/Depth-Anything-V2-Small)
# for the Qualcomm NPU (NpuDepth). Needs the official repo code + weights; see tools/depth_npu/README.md. Output Pearson r vs the int8 model >= 0.999.
( cd "$(dirname "$0")/depth_npu" 2>/dev/null || cd ../../../../../tools/depth_npu
  "${DEPTH_PY:-$HOME/.venvs/pilot/bin/python}" export_rel.py && cp dav2s_rel_448x252_fp32.onnx ../../app/src/main/assets/models/ )
