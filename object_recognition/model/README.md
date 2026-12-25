# The recognition model

`efficientdet_lite0_int8.onnx` is Google's EfficientDet-Lite0, the small 8-bit version, trained on the COCO pictures. It is [licensed under Apache 2.0](https://huggingface.co/litert-community/MediaPipe-ObjectDetector-EfficientDet-Lite0).

`convert.py` downloads Google's original file, checks it, and turns it into this one. Only the file format changes, plus one rounding fix that the script explains. You only need it to change the model.
