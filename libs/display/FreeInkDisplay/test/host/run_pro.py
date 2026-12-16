#!/usr/bin/env python3
"""Compile the complete Pro drivers and display facade against a recording bus."""
from pathlib import Path
import concurrent.futures
import os
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
LIB = HERE.parents[1]
with tempfile.TemporaryDirectory(prefix="freeink-pro-test-") as directory:
    root = Path(directory)
    for folder in ("src/driver", "src/bus", "src/lut", "include"):
        (root / folder).mkdir(parents=True, exist_ok=True)
    drivers = ("Ssd1677", "Uc8179", "Uc8279X4")
    for name in drivers:
        for ext in ("h", "cpp"):
            shutil.copy2(LIB / f"src/driver/{name}Driver.{ext}", root / f"src/driver/{name}Driver.{ext}")
    for header in (LIB / "src/driver").glob("*.h"):
        shutil.copy2(header, root / "src/driver" / header.name)
    shutil.copy2(LIB / "include/LgfxEpdConfig.h", root / "include/LgfxEpdConfig.h")
    shutil.copy2(LIB / "src/FreeInkDisplay.cpp", root / "src/FreeInkDisplay.cpp")
    shutil.copy2(LIB / "include/FreeInkDisplay.h", root / "include/FreeInkDisplay.h")
    shutil.copy2(LIB / "include/GrayscaleCapabilities.h", root / "include/GrayscaleCapabilities.h")
    for name in ("Ssd1677Luts.h", "Uc8279X3Luts.h", "UltraChipDirectGrayLuts.h", "X4ProTextAaLuts.h", "X4ProImageLuts.h",
                 "Uc8179Gray16Luts.h"):
        shutil.copy2(LIB / f"src/lut/{name}", root / f"src/lut/{name}")
    for name in ("Arduino.h", "BoardConfig.h", "SPI.h", "esp_heap_caps.h", "sdkconfig.h"):
        shutil.copy2(HERE / "pro_stubs" / name, root / name)
    shutil.copy2(HERE / "pro_stubs/EpdBus.h", root / "src/bus/EpdBus.h")
    # The identity check gets its own copy of the tree: it adds a declaration to SPI.h.
    identity_root = Path(directory) / "identity"
    shutil.copytree(root, identity_root, ignore=shutil.ignore_patterns("identity"))

    def model(single, diagnostics):
        exe = root / (("single" if single else "dual") + ("-diagnostics" if diagnostics else ""))
        command = [os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                   "-Wno-unused-parameter", "-Wno-unused-function", "-DBOARD_HAS_PSRAM=1",
                   "-DARDUINO=1", "-DFREEINK_DEVICE_METALIO_EINK4=1", "-DFREEINK_DEVICE_ONEPAGE=1",
                   "-DFREEINK_CHECK_LEND_STATEMENTS=1",
                   "-I"+str(root), "-I"+str(root / "include")]
        if single:
            command += ["-DEINK_DISPLAY_SINGLE_BUFFER_MODE=1"]
        if diagnostics:
            command += ["-DFREEINK_PLANE_DIAGNOSTICS=1"]
        command += [str(HERE / "test_pro.cpp"), str(root / "src/FreeInkDisplay.cpp")]
        command += [str(root / f"src/driver/{name}Driver.cpp") for name in drivers]
        return [command + ["-o", str(exe)], [str(exe)], [str(exe), "sticky"], [str(exe), "metalio"],
                [str(exe), "onepage"]]

    def identity():
        # Header-check every concrete driver against the shared identity contract.
        # The IT8951 header only needs a declaration for its owned Arduino SPI reference.
        spi = identity_root / "SPI.h"
        spi.write_text(spi.read_text() + "\nclass SPIClass;\n")
        # Compile the production selector with all three X4-family drivers enabled.
        exe = identity_root / "controller-identity"
        command = [os.environ.get("CXX", "c++"), "-std=c++17", "-DARDUINO=1",
                   "-DFREEINK_DRIVER_SSD1677=1", "-DFREEINK_DRIVER_UC8179=1", "-DFREEINK_DRIVER_UC8279_X4=1",
                   "-I" + str(identity_root), "-I" + str(identity_root / "include"),
                   str(HERE / "test_controller_identity.cpp"), str(identity_root / "src/FreeInkDisplay.cpp")]
        command += [str(identity_root / f"src/driver/{name}Driver.cpp") for name in drivers]
        return [command + ["-o", str(exe)], [str(exe)]]

    def run_steps(steps):
        # Builds run side by side; each one's output is kept and printed whole, in order, afterwards.
        output = []
        for step in steps:
            done = subprocess.run(step, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
            output.append(done.stdout)
            if done.returncode != 0:
                output.append(f"FAIL: {' '.join(step[:1] + step[-2:])} exited {done.returncode}\n")
                return False, "".join(output)
        return True, "".join(output)

    # Each buffer model with and without the plane diagnostics: without them is what release builds run.
    jobs = [model(single, diagnostics)
            for single, diagnostics in ((False, False), (True, False), (False, True), (True, True))]
    jobs.append(identity())
    with concurrent.futures.ThreadPoolExecutor(max_workers=min(len(jobs), os.cpu_count() or 1)) as pool:
        results = list(pool.map(run_steps, jobs))
    for ok, output in results:
        sys.stdout.write(output)
    if not all(ok for ok, _ in results):
        sys.exit(1)
    print("SSD1677/UC8179/UC8279 facade controller identity and unselected state passed")
