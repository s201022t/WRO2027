"""Host-only C++ regression tests. No simulator, serial port or BLE required."""
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

from App.communication.records import unpack

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("name", ["runtime", "motion"])
def test_cpp(tmp_path, name):
    compiler = os.environ.get("CXX") or shutil.which("g++") or shutil.which("clang++")
    cmd = [compiler] if compiler else [sys.executable, "-m", "ziglang", "c++"]
    exe = tmp_path / (name + (".exe" if os.name == "nt" else ""))
    subprocess.run([*cmd, "-std=c++17", "-pthread", "-Wall", "-Wextra", "-IRobot/include",
                    f"Tests/{name}.cpp", "-o", exe], cwd=ROOT, check=True)
    binary = tmp_path / "fixture.bin"
    subprocess.run([exe, *([binary] if name == "runtime" else [])], timeout=30, check=True)
    if name == "runtime":
        meta, rows = unpack(binary.read_bytes(), 777, 2)
        assert meta["stride"] == 20 and meta["count"] == 2 and not meta["anomalies"]
        row = rows[-1]
        assert (row[1], row[5], row[7], row[11]) == (-42, 3.25, -93, 1234)
        assert row[18:23] == (-207, 3, 9, 0x12, 0x31)
        assert row[26:29] == (223, -310, 524) and row[-2] == 1
