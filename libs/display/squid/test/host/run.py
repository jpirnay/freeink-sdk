#!/usr/bin/env python3
"""Runs the scan's frame bookkeeping (src/esp32/frame_pass.h) against flash writes of every pattern, its bounce buffer
refills (src/esp32/bounce_ring.h) against late interrupts, the pixel pair rendering against the reference kernels, the
changed spans and the darkened edges of erased text against the rule worked out pixel by pixel, how early the scan
starts against late frames (src/core/scan_start.h), the ED047TC2 tables against epdiy's, and the display object with a
simulated panel."""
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
    "changes_only_test": [*core, "src/waveforms/ed047tc2_tables.c"],
    "erased_edges_test": [*core, "src/waveforms/ed047tc2_tables.c"],
    "scan_start_test": [*core, "src/waveforms/ed047tc2_tables.c"],
    "ed047tc2_tables_test": [*core],  # includes src/waveforms/ed047tc2_tables.c
    "display_test": [*core, "src/display.c", "src/esp32/timer_task.c", "src/sim/panel_sim.c", "src/sim/png.c",
                     "test/host/synthetic_waveforms.c"],
}


def run(name, temporary):
    exe = Path(temporary) / name
    subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-O1", "-Wall", "-Wextra", "-Werror", *SANITIZERS,
                    "-I", str(squid / "src"), "-I", str(squid / "include"), "-I", str(squid),
                    "-I", str(here), "-I", str(here / "esp_stubs"),
                    "-I", str(squid / "third_party/epdiy_types/include"), str(here / f"{name}.c"),
                    *(str(squid / source) for source in TESTS[name]), "-o", str(exe), "-lm"], check=True)
    result = subprocess.run([str(exe)], stdout=subprocess.PIPE, text=True)
    if result.returncode:
        raise SystemExit(f"{result.stdout}{name} FAILED ({result.returncode})")
    return result.stdout


with tempfile.TemporaryDirectory(prefix="squid-host-") as directory, ThreadPoolExecutor() as pool:
    for output in pool.map(lambda name: run(name, directory), TESTS):
        print(output, end="")
print(f"squid host tests PASS ({len(TESTS)})")
