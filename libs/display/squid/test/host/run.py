#!/usr/bin/env python3
"""Runs the scan's frame bookkeeping (src/esp32/frame_pass.h) against flash writes of every pattern, its bounce buffer
refills (src/esp32/bounce_ring.h) against late interrupts, and the pixel pair rendering against the reference kernels."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import subprocess
import tempfile

# Unset: ASan and UBSan. Empty where they do not link (MinGW): SANITIZERS= python <this script>
SANITIZERS = os.environ.get("SANITIZERS", "-fsanitize=address,undefined").split()

here = Path(__file__).resolve().parent
squid = here.parents[1]
core = [f"src/core/{name}.c" for name in ("engine", "render_fast", "pixels", "simd", "plan", "waveform")]
TESTS = {
    "frame_pass_test": [],
    "bounce_ring_test": [],
    "pixel_pair_test": [*core, "src/waveforms/ed047tc2_tables.c"],
    "erased_edges_test": [*core, "src/waveforms/ed047tc2_tables.c"],
}


def run(name, temporary):
    exe = Path(temporary) / name
    subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror", *SANITIZERS,
                    "-I", str(squid / "src"), "-I", str(squid / "include"), "-I", str(squid),
                    "-I", str(squid / "third_party/epdiy_types/include"), str(here / f"{name}.c"),
                    *(str(squid / source) for source in TESTS[name]), "-o", str(exe)], check=True)
    return subprocess.run([str(exe)], check=True, stdout=subprocess.PIPE, text=True).stdout


with tempfile.TemporaryDirectory(prefix="squid-host-") as directory, ThreadPoolExecutor() as pool:
    for output in pool.map(lambda name: run(name, directory), TESTS):
        print(output, end="")
print(f"squid host tests PASS ({len(TESTS)})")
