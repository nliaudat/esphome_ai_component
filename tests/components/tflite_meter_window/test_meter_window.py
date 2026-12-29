"""PC test of tflite_meter_window: the reading rule on the test vectors and on special cases.

Needs g++ (or the compiler in the CXX variable).

    python tests/components/tflite_meter_window/test_meter_window.py
"""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]


def main() -> None:
    """Compile and run window_test.cpp."""
    compiler = shutil.which(os.environ.get("CXX", "g++"))
    assert compiler, "no C++ compiler found"
    # On Windows the compiler's own libraries must come before other copies on PATH.
    path = os.pathsep.join((str(Path(compiler).parent), os.environ["PATH"]))
    env = {**os.environ, "PATH": path}
    with tempfile.TemporaryDirectory() as folder:
        # ESPHome generates this header; without the runtime's define only the rule is built.
        core = Path(folder) / "esphome" / "core"
        core.mkdir(parents=True)
        (core / "defines.h").touch()
        program = Path(folder) / "window_test.exe"
        subprocess.run(
            [
                compiler,
                "-std=gnu++20",
                "-Wall",
                "-Wextra",
                "-Werror",
                f"-I{folder}",
                f"-I{ROOT / 'components' / 'tflite_meter_window'}",
                f"-I{ROOT / 'samples' / 'meter_window'}",
                str(HERE / "window_test.cpp"),
                "-o",
                str(program),
            ],
            check=True,
            env=env,
        )
        subprocess.run([str(program)], check=True, env=env)
    print("reading rule: vectors and special cases match")


if __name__ == "__main__":
    main()
