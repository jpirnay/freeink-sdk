#!/usr/bin/env python3
"""Runs the scan's frame bookkeeping (src/esp32/frame_pass.h) against flash writes of every pattern."""
from pathlib import Path
import os
import subprocess
import tempfile

# Unset: ASan and UBSan. Empty where they do not link (MinGW): SANITIZERS= python <this script>
SANITIZERS = os.environ.get("SANITIZERS", "-fsanitize=address,undefined").split()

here = Path(__file__).resolve().parent
squid = here.parents[1]
with tempfile.TemporaryDirectory(prefix="squid-frame-pass-") as temporary:
    exe = Path(temporary) / "frame_pass_test"
    subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror", *SANITIZERS,
                    "-I", str(squid / "src"), str(here / "frame_pass_test.c"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
