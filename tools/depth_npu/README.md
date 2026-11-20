# NPU depth model (0.17.0)
`export_rel.py` exports Depth Anything V2 Small (Apache-2.0) RELATIVE depth to a fixed-shape fp32 ONNX at the phone's 448x252 input
(input `pixel_values`, output `predicted_depth`, opset 17), the same weights as the bundled int8 model. Inputs it needs:
- the official Depth-Anything-V2 repo code (`depth_anything_v2/` package) on `sys.path`
- `depth_anything_v2_vits.pth` from huggingface.co/depth-anything/Depth-Anything-V2-Small
Paths at the top of the script point at the lab copies (camera-parity/provenance_bench); edit for another machine.
On the Fold 7 (SM8750) this model runs fully on QNN HTP fp16 in 7.8 ms (DepthBench 0.4), output r 0.9998 vs CPU fp32.
