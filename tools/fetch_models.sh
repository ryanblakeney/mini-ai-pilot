#!/bin/bash
# Fetch the two free models the app bundles. Licenses: YOLOX (Apache-2.0, Megvii), Depth Anything V2 Small (Apache-2.0, ONNX build by onnx-community).
set -euo pipefail
cd "$(dirname "$0")/../app/src/main/assets/models"
curl -L -o yolox_nano.onnx https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx
curl -L -o depth_anything_v2_small_q.onnx https://huggingface.co/onnx-community/depth-anything-v2-small/resolve/main/onnx/model_quantized.onnx
