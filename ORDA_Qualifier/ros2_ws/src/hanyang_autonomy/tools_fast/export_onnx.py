"""Export models/best.pt to models/fast_detector.onnx for hanyang_autonomy.fast.onnx_detection (dev machine only).

Needs ultralytics + onnx (+ onnxslim) on the dev machine, nothing at run time:
  PYTHONPATH=<dir with onnx, onnxslim> python3 tools_fast/export_onnx.py
Exports at 384x640 (the letterboxed size ultralytics uses for 640x360 frames at imgsz 640), opset 12, and cuts the
graph before the Detect head's final stride multiply ('/model.23/Mul_2'), which OpenCV 4.6's dnn cannot run; the
node applies the strides (8/16/32) itself. Outputs: grid-unit xywh (1, 4, 5040) and class sigmoid (1, 6, 5040).
"""
import shutil
import sys
import tempfile
from pathlib import Path

import onnx
from ultralytics import YOLO

PKG = Path(__file__).resolve().parents[1]
SRC = PKG / 'models' / 'best.pt'
DST = PKG / 'models' / 'fast_detector.onnx'
OUTPUTS = ['/model.23/Concat_2_output_0', '/model.23/Sigmoid_output_0']


def main():
    with tempfile.TemporaryDirectory() as tmp:
        pt = Path(tmp) / 'best.pt'
        shutil.copy(SRC, pt)
        full = Path(YOLO(str(pt)).export(format='onnx', imgsz=(384, 640), opset=12, simplify=True,
                                         dynamic=False, half=False, nms=False))
        onnx.utils.extract_model(str(full), str(DST), ['images'], OUTPUTS)
    model = onnx.load(str(DST))
    print(DST, [o.name for o in model.graph.output], DST.stat().st_size, 'bytes')


if __name__ == '__main__':
    sys.exit(main())
