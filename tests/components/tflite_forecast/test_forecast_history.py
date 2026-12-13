"""PC test of tflite_forecast: the history code and the model against the published values.

Needs g++ (or the compiler in the CXX variable). The model check also needs numpy and
ai_edge_litert, and is skipped without them.

    python tests/components/tflite_forecast/test_forecast_history.py
"""

import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
COMPONENT = ROOT / "components" / "tflite_forecast"
MODEL = ROOT / "samples" / "models" / "forecast.tflite"


def _constant_history_inputs() -> list[float]:
    """Compile and run history_test.cpp; return the inputs it prints."""
    compiler = shutil.which(os.environ.get("CXX", "g++"))
    assert compiler, "no C++ compiler found"
    # On Windows the compiler's own libraries must come before other copies on PATH.
    path = os.pathsep.join((str(Path(compiler).parent), os.environ["PATH"]))
    env = {**os.environ, "PATH": path}
    with tempfile.TemporaryDirectory() as folder:
        program = Path(folder) / "history_test.exe"
        subprocess.run(
            [
                compiler,
                "-std=gnu++20",
                "-Wall",
                "-Wextra",
                "-Werror",
                f"-I{COMPONENT}",
                str(HERE / "history_test.cpp"),
                "-o",
                str(program),
            ],
            check=True,
            env=env,
        )
        # stderr is not captured: it names a failed check.
        result = subprocess.run(
            [str(program)], check=True, stdout=subprocess.PIPE, text=True, env=env
        )
    return [float(line) for line in result.stdout.split()]


def _check_model(cases: list[dict]) -> None:
    try:
        from ai_edge_litert.interpreter import Interpreter
        import numpy as np
    except ImportError:
        print("model check skipped: numpy and ai_edge_litert are not installed")
        return
    interpreter = Interpreter(model_path=str(MODEL))
    interpreter.allocate_tensors()
    input_index = interpreter.get_input_details()[0]["index"]
    output_index = interpreter.get_output_details()[0]["index"]
    for case in cases:
        interpreter.set_tensor(input_index, np.array([case["inputs"]], np.float32))
        interpreter.invoke()
        outputs = interpreter.get_tensor(output_index)[0]
        worst = np.abs(outputs - np.array(case["outputs"])).max()
        assert worst < 0.001, f"{case['name']}: the outputs differ by {worst}"
    print(f"model: {len(cases)} cases within 0.001 deg C")


def main() -> None:
    vectors = json.loads((HERE / "forecast-test-vectors.json").read_text("utf-8"))
    digest = hashlib.sha256(MODEL.read_bytes()).hexdigest()
    assert digest == vectors["model_sha256"], "the model is not the one of the vectors"

    constant = vectors["cases"][0]
    inputs = _constant_history_inputs()
    assert len(inputs) == len(constant["inputs"])
    for name, value, expected in zip(
        vectors["input_names"], inputs, constant["inputs"], strict=True
    ):
        assert abs(value - expected) < 1e-4, f"{name}: {value}, expected {expected}"
    print("history: rules, changing history and constant history inputs match")

    _check_model(vectors["cases"])


if __name__ == "__main__":
    main()
