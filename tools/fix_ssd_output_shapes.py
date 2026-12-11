"""Write static output shapes into a TFLite SSD model.

TFLite_Detection_PostProcess sets its output shapes at run time, so the stock
SSD MobileNet files store empty shapes for them. TFLite Micro and the
tflite_detection config check need them in the flatbuffer: boxes [1, N, 4],
classes [1, N], scores [1, N] and count [1].

Usage: python -I tools/fix_ssd_output_shapes.py IN.tflite OUT.tflite [N]
"""

import sys

from tensorflow.lite.python import schema_py_generated as schema
import flatbuffers


def main(src: str, dst: str, detections: int) -> None:
    with open(src, "rb") as f:
        model = schema.ModelT.InitFromObj(schema.Model.GetRootAs(bytearray(f.read()), 0))
    graph = model.subgraphs[0]
    shapes = [[1, detections, 4], [1, detections], [1, detections], [1]]
    for index, shape in zip(graph.outputs, shapes):
        tensor = graph.tensors[index]
        tensor.shape = shape
        tensor.shapeSignature = shape
    builder = flatbuffers.Builder(1024)
    builder.Finish(model.Pack(builder), b"TFL3")
    with open(dst, "wb") as f:
        f.write(builder.Output())


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 10)
