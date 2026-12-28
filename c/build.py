"""Compile c/pid.c into a platform-appropriate shared library for ctypes."""

from __future__ import annotations

import platform
import shutil
import subprocess
import sys
from pathlib import Path

C_DIR = Path(__file__).resolve().parent
SRC_FILE = C_DIR / "pid.c"


def target_library_path() -> Path:
    """Return the expected shared library path for the current OS."""
    system = platform.system()
    if system == "Windows":
        return C_DIR / "pid.dll"
    if system == "Darwin":
        return C_DIR / "libpid.dylib"
    return C_DIR / "libpid.so"


def build() -> int:
    """Compile c/pid.c using gcc or clang with strict C99 flags."""
    compiler = shutil.which("gcc") or shutil.which("clang")
    if compiler is None:
        print(
            "No C99 compiler (gcc/clang) found on PATH. "
            "Pure-Python fallback will be used."
        )
        return 1

    output = target_library_path()
    cmd = [
        compiler,
        "-std=c99",
        "-O2",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-shared",
    ]
    if platform.system() == "Windows":
        cmd.append("-static-libgcc")
    else:
        cmd.append("-fPIC")
    cmd.extend([str(SRC_FILE), "-o", str(output)])

    print(f"Running: {' '.join(cmd)}")
    result = subprocess.run(cmd, check=False)
    if result.returncode == 0:
        print(f"Built {output}")
    return result.returncode


if __name__ == "__main__":
    sys.exit(build())
