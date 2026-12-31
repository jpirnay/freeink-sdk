#!/usr/bin/env python3
"""Check the T5S3's gray table (SquidTone.h): text grays kept, tones rising, only for the temperatures it was made for."""
from pathlib import Path
import os
import subprocess
import tempfile

# Unset: ASan and UBSan. Empty where they do not link (MinGW): SANITIZERS= python <this script>
SANITIZERS = os.environ.get("SANITIZERS", "-fsanitize=address,undefined").split()

here = Path(__file__).resolve().parent
with tempfile.TemporaryDirectory(prefix="freeink-squid-tone-") as directory:
    exe = Path(directory) / "squid-tone"
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O2", "-g", "-Wall", "-Wextra",
                    *SANITIZERS, "-fno-omit-frame-pointer", "-I" + str(here.parents[1] / "src/driver"),
                    str(here / "test_squid_tone.cpp"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
