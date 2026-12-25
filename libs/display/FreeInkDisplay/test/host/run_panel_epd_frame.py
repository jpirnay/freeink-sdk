#!/usr/bin/env python3
"""Check the frames LgfxEpdDriver writes straight into Panel_EPD's buffer against Panel_EPD's own quantiser."""
from pathlib import Path
import os
import subprocess
import tempfile

# Unset: ASan and UBSan. Empty where they do not link (MinGW): SANITIZERS= python <this script>
SANITIZERS = os.environ.get("SANITIZERS", "-fsanitize=address,undefined").split()

here = Path(__file__).resolve().parent
with tempfile.TemporaryDirectory(prefix="freeink-panel-epd-frame-") as directory:
    exe = Path(directory) / "panel-epd-frame"
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
                    *SANITIZERS, "-I" + str(here.parents[1] / "src/driver"),
                    str(here / "test_panel_epd_frame.cpp"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
