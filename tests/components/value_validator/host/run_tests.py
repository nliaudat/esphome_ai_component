#!/usr/bin/env python3
"""Build and run the value_validator host tests. Needs a C++20 compiler (g++ or clang++)."""

import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
COMPONENT = HERE.parents[3] / "components" / "value_validator"


def main() -> int:
    compiler = os.environ.get("CXX") or shutil.which("g++") or shutil.which("clang++")
    if not compiler:
        print("No C++ compiler found, set CXX", file=sys.stderr)
        return 1
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env["PATH"]
    with tempfile.TemporaryDirectory() as build:
        binary = Path(build) / "test_value_validator.exe"
        # The component includes its own header relative to its folder.
        command = [
            compiler,
            "-std=c++20",
            "-Wall",
            f"-I{HERE / 'stubs'}",
            f"-I{COMPONENT}",
            str(HERE / "test_value_validator.cpp"),
            str(COMPONENT / "value_validator.cpp"),
            "-o",
            str(binary),
        ]
        subprocess.run(command, check=True, env=env)
        return subprocess.run([str(binary)], check=False, env=env).returncode


if __name__ == "__main__":
    sys.exit(main())
