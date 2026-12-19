#!/usr/bin/env python3
"""Test the common C controller without Webots or an ARM board."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parent.parent
with tempfile.TemporaryDirectory(prefix="balancing-test-") as directory:
    binary = Path(directory) / "test_control"
    subprocess.run([os.environ.get("HOST_CC", "cc"), "-std=c11", "-Wall", "-Wextra",
                    "-Werror", "-pedantic", "-I", str(root / "include"),
                    str(root / "src/balance_control.c"), str(root / "tests/test_balance_control.c"),
                    "-lm", "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
    guard = Path(directory) / "test_drive_guard"
    subprocess.run([os.environ.get("HOST_CC", "cc"), "-std=c11", "-Wall", "-Wextra",
                    "-Werror", "-pedantic", "-I", str(root / "include"),
                    str(root / "src/drive_guard.c"), str(root / "tests/test_drive_guard.c"),
                    "-o", str(guard)], check=True)
    subprocess.run([str(guard)], check=True)
