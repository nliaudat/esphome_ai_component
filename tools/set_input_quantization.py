"""Give the uint8 input tensors of a TFLite model an explicit scale and zero point.

MoveNet's uint8 input carries no quantization parameters: it takes raw 0-255
pixels, which is a scale of 1 and a zero point of 0. The tflite_model_io reader
warns about that guess; this writes the same values into the model, so the
warning goes away and the model behaves the same.

Usage: python -I tools/set_input_quantization.py IN.tflite OUT.tflite
"""

import sys

from tensorflow.lite.python import schema_py_generated as schema
import flatbuffers


def main(src: str, dst: str) -> None:
    with open(src, "rb") as f:
        model = schema.ModelT.InitFromObj(schema.Model.GetRootAs(bytearray(f.read()), 0))
    graph = model.subgraphs[0]
    for index in graph.inputs:
        tensor = graph.tensors[index]
        if tensor.type == schema.TensorType.UINT8 and not (
            tensor.quantization and tensor.quantization.scale
        ):
            quantization = schema.QuantizationParametersT()
            quantization.scale = [1.0]
            quantization.zeroPoint = [0]
            tensor.quantization = quantization
    builder = flatbuffers.Builder(1024)
    builder.Finish(model.Pack(builder), b"TFL3")
    with open(dst, "wb") as f:
        f.write(builder.Output())


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
