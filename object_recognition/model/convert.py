"""Makes efficientdet_lite0_int8.onnx from Google's file. Only needed to change the model.

  python3 -m venv env && env/bin/pip install tf2onnx onnx tensorflow-cpu
  env/bin/python object_recognition/model/convert.py
"""
import hashlib
import subprocess
import sys
import tempfile
import urllib.request
from pathlib import Path

import numpy as np
import onnx
from onnx import numpy_helper

URL = ("https://storage.googleapis.com/mediapipe-models/object_detector/"
       "efficientdet_lite0/int8/1/efficientdet_lite0.tflite")
SHA256 = "0720bf247bd76e6594ea28fa9c6f7c5242be774818997dbbeffc4da460c723bb"
OUTPUT = Path(__file__).with_name("efficientdet_lite0_int8.onnx")

data = urllib.request.urlopen(URL).read()
if hashlib.sha256(data).hexdigest() != SHA256:
    sys.exit("The downloaded model is not the expected one")
with tempfile.TemporaryDirectory() as folder:
    source, converted = Path(folder, "model.tflite"), Path(folder, "model.onnx")
    source.write_bytes(data)
    subprocess.run([sys.executable, "-m", "tf2onnx.convert", "--tflite", source,
                    "--output", converted, "--opset", "13"], check=True)
    model = onnx.load(converted)

# Two layers enlarge 3x3 to 5x5. The converter writes 5/3 as 1.6666666, which rounds down to 4x4.
fixed = 0
for value in model.graph.initializer:
    scales = numpy_helper.to_array(value)
    if scales.dtype == np.float32 and scales.shape == (4,) and abs(scales[2] - 5 / 3) < 1e-3:
        scales = np.array([1, 1, 1.67, 1.67], np.float32)
        value.CopyFrom(numpy_helper.from_array(scales, value.name))
        fixed += 1
if fixed != 1:
    sys.exit(f"Expected one 5/3 scale to correct, found {fixed}")
onnx.save(model, OUTPUT)
print(f"Saved {OUTPUT}")
