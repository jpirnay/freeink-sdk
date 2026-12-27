#!/usr/bin/env python3
"""Run blockInTightHeap (a framebuffer in a block the allocator passes over) against a model of the allocator."""
from pathlib import Path
import os
import subprocess
import tempfile

# Unset: ASan and UBSan. Empty where they do not link (MinGW): SANITIZERS= python <this script>
SANITIZERS = os.environ.get("SANITIZERS", "-fsanitize=address,undefined").split()

here = Path(__file__).resolve().parent
with tempfile.TemporaryDirectory(prefix="freeink-tight-heap-") as directory:
    exe = Path(directory) / "tight-heap"
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", *SANITIZERS,
                    "-I" + str(here.parents[1] / "src"), str(here / "test_block_in_tight_heap.cpp"), "-o", str(exe)],
                   check=True)
    subprocess.run([str(exe)], check=True)
