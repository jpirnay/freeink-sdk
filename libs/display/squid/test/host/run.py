#!/usr/bin/env python3
"""Runs squid's own host tests under ASan and UBSan, and its assembly kernels in the interpreter. Ours, not squid's: its
CMake build does the same without the sanitizers. Left out: the test that needs squid's example board."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import subprocess
import sys
import tempfile

# Unset: ASan and UBSan. Empty where they do not link (MinGW): SANITIZERS= python <this script>
SANITIZERS = os.environ.get("SANITIZERS", "-fsanitize=address,undefined").split()

tests = Path(__file__).resolve().parents[1]
squid = tests.parent
CORE = [f"src/core/{path.name}" for path in sorted((squid / "src/core").glob("*.c"))]
SIM = [f"src/sim/{path.name}" for path in sorted((squid / "src/sim").glob("*.c"))]
METALIO = ["src/waveforms/metalio_tables.c", *(f"third_party/metalio_waveforms/src/{name}.c" for name in
                                                ("my_waveform", "my_waveform_trim"))]
ALL_TABLES = [*METALIO, "src/waveforms/epdiy_tables.c"]
ED047TC2 = ["src/waveforms/ed047tc2_tables.c"]
SYNTHETIC = ["test/synthetic_waveforms.c"]
WITH_SIMD = ["-DSQUID_USE_SIMD=1"]
TESTS = {
    "test_waveform": [*CORE, *SIM, *ALL_TABLES, *SYNTHETIC],
    "test_pixels": [*CORE, *SIM, *ALL_TABLES, *SYNTHETIC],
    "test_plan": [*CORE, *SIM, *ALL_TABLES, *SYNTHETIC],
    "test_scan_start": [*CORE, *ALL_TABLES, *SYNTHETIC],
    "test_engine": [*CORE, *SIM, *ALL_TABLES, *SYNTHETIC],
    "test_timing": CORE,
    "test_scan_feed": [],
    "test_pixel_pairs": [*CORE, *ALL_TABLES, *SYNTHETIC],
    "test_changes_only": [*CORE, *ED047TC2],
    "test_erased_edges": [*CORE, *ED047TC2],
    "test_ed047tc2_tables": CORE,  # includes src/waveforms/ed047tc2_tables.c
    "test_display": [*CORE, *SIM, *SYNTHETIC, "src/display.c", "src/esp32/timer_task.c"],
}
# The same tests with the vector path on, plain C in place of the assembly.
SIMD_TESTS = ["test_pixels", "test_engine", "test_pixel_pairs", "test_changes_only", "test_erased_edges"]


def run(job, temporary):
    name, simd = job
    exe = Path(temporary) / (name + ("_simd" if simd else ""))
    sources = [*TESTS[name], *(["test/simd_stand_in.c"] if simd else [])]
    includes = ["include", "src", "src/core", "test", "third_party/epdiy_types/include",
                "test/esp_stubs" if name == "test_display" else "src/waveforms/host_stubs"]
    subprocess.run([os.environ.get("CC", "cc"), "-std=gnu11", "-O1", "-w", *SANITIZERS, *(WITH_SIMD if simd else []),
                    f'-DTEST_OUTPUT_DIR="{temporary}"', *(f"-I{squid / path}" for path in includes),
                    str(tests / f"{name}.c"), *(str(squid / source) for source in sources), "-o", str(exe), "-lm"],
                   check=True)
    result = subprocess.run([str(exe)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if result.returncode:
        raise SystemExit(f"{result.stdout}{exe.name} FAILED ({result.returncode})")


def run_kernels(_, __):
    subprocess.run([sys.executable, str(tests / "run_simd_kernels.py")], check=True, stdout=subprocess.DEVNULL)


jobs = [(run, (name, False)) for name in TESTS] + [(run, (name, True)) for name in SIMD_TESTS] + [(run_kernels, None)]
with tempfile.TemporaryDirectory(prefix="squid-host-") as directory, ThreadPoolExecutor() as pool:
    for _ in pool.map(lambda job: job[0](job[1], directory), jobs):
        pass
print(f"squid host tests PASS ({len(jobs)})")
