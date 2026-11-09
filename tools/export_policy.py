#!/usr/bin/env python3
"""Export a trained SB3 SAC actor to ONNX for the phone (deterministic action, tanh-squashed, +-1).
Usage (on the machine with the trained model, CPU is fine):  export_policy.py policy_final.zip policy.onnx [--residual]
Then copy policy.onnx (and the printed policy.json) to the phone app's files folder (see README)."""
import sys, json, torch, numpy as np
from stable_baselines3 import SAC
src, dst = sys.argv[1], sys.argv[2]
model = SAC.load(src, device="cpu")
class Actor(torch.nn.Module):
    def __init__(self, a): super().__init__(); self.a = a
    def forward(self, obs): return self.a(obs, deterministic=True)
actor = Actor(model.policy.actor).eval()
x = torch.zeros(1, 15)
torch.onnx.export(actor, x, dst, input_names=["obs"], output_names=["action"], opset_version=17, dynamic_axes=None)
import onnxruntime as ort
s = ort.InferenceSession(dst)
for _ in range(5):
    o = np.random.randn(1, 15).astype(np.float32)
    ref = model.predict(o[0], deterministic=True)[0]
    got = s.run(None, {"obs": o})[0][0]
    assert np.allclose(ref, got, atol=1e-4), (ref, got)
print("parity OK on 5 random observations")
json.dump({"residual": "--residual" in sys.argv}, open(dst.replace(".onnx", ".json"), "w"))
print("wrote", dst, "and", dst.replace(".onnx", ".json"))
