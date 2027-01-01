#!/usr/bin/env python3
"""The display simulator: the facade and every panel driver a firmware env links, over models of the controllers'
planes and the glass, checked after every call (sim/README.md).

usage: run_sim.py [--sdk ROOT] [--tag NAME] [--flavour a,b] [--buffers dual,single] [--no-costs] [--bless]
                  [--build-only] [--verbose] [-- arguments for the simulator]

--sdk       the SDK tree whose display library is built (default: this one). The simulator's own files always come
            from this tree, so an older tree can be run against today's checks: the acceptance runs on the parents of
            the fixes it catches.
--tag       names the build folder under .cache/display-sim/ (default: "tip"; give another tree its own).
--flavour   the firmware envs to build (default: all). A flavour is the -D set one env compiles the display library
            with and the drivers BoardConfig.h links for it.
--buffers   dual, single or both (default): single defines EINK_DISPLAY_SINGLE_BUFFER_MODE.
--no-costs  do not compare the hand cases' refresh costs with sim/costs.txt, nor every board's capability answers
            with sim/capabilities.txt (implied by --sdk and by simulator arguments that change which cases run).
--bless     write the costs and capabilities of this run into those files instead of comparing.
--verbose   print every line the simulator printed, not only its failures.

Everything after "--" goes to the simulator: --walks N, --seed S, --board SUBSTR, --replay SEQ, --trace CASE, ...
SANITIZERS: unset builds with ASan and UBSan; empty builds without (MinGW, where they do not link).
"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import argparse
import hashlib
import os
import re
import shutil
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[4]
SIM = HERE / "sim"
LIB = "libs/display/FreeInkDisplay"
SQUID = "libs/display/squid"
T5S3 = "libs/hardware/BoardT5S3"
COSTS = SIM / "costs.txt"
CAPABILITIES = SIM / "capabilities.txt"
PSRAM = "-DBOARD_HAS_PSRAM=1"
X4_FAMILY = ("Ssd1677", "Uc8179", "Uc8279X4")
# Per env: the defines its platformio.sample.ini section compiles the library with, and the drivers it links.
FLAVOURS = {
    "c3": (["-DFREEINK_DEVICE_X4=1", "-DFREEINK_DEVICE_X3=1", "-DFREEINK_X4_OVERCLOCK_SPI"],
           X4_FAMILY + ("Uc8253X3", "Uc8279")),
    "x4pro": (["-DFREEINK_DEVICE_X4PRO=1", PSRAM], X4_FAMILY),
    "x4c": (["-DFREEINK_DEVICE_X4CLASSIC=1", PSRAM], X4_FAMILY),
    "picco": (["-DFREEINK_DEVICE_PICCO=1", PSRAM], ("Ssd1677", "Ssd2677")),
    "sticky": (["-DFREEINK_DEVICE_STICKY=1", PSRAM], ("Ssd1677", "Ssd2677")),
    "murphy": (["-DFREEINK_DEVICE_MURPHY=1", "-DFREEINK_MURPHY_GRAY=1", PSRAM], ("Uc8253Murphy",)),
    "eego_a4": (["-DFREEINK_DEVICE_EEGO_A4=1", PSRAM], ("Uc8279cA4",)),
    "lilygo": (["-DFREEINK_DEVICE_LILYGO=1", "-DFREEINK_USE_SQUID=1", PSRAM], ("Squid",)),
    # Witch Reader's comparison build of the same board.
    "lilygo_lgfx": (["-DFREEINK_DEVICE_LILYGO=1", "-DFREEINK_USE_SQUID=0",
                     "-DFREEINK_LGFX_EPD_CONFIG=lilygoT5S3LgfxConfig", PSRAM], ("LgfxEpd",)),
}
# What a driver needs beside its own source, under the build root.
DRIVER_SOURCES = {"Squid": ("squid/src/display.c",)}
SANITIZERS = os.environ.get("SANITIZERS", "-fsanitize=address,undefined").split()


def sdk_files(sdk: Path):
    """(source, path under the build root) for every SDK file the simulator compiles."""
    lib = sdk / LIB
    for folder in ("src/driver", "src/lut"):
        for item in sorted((lib / folder).glob("*")):
            if item.is_file():
                yield item, Path(folder) / item.name
    for item in sorted((lib / "include").glob("*.h")):
        yield item, Path("include") / item.name
    yield lib / "src/FreeInkDisplay.cpp", Path("src/FreeInkDisplay.cpp")
    # SQUID: the display object and the headers. The engine, scan and power supply under it are stubs/lilygo's.
    for item in sorted((sdk / SQUID / "include/squid").glob("*.h")):
        yield item, Path("squid/include/squid") / item.name
    for name in ("display.c", "esp32/timer_task.h"):
        yield sdk / SQUID / "src" / name, Path("squid/src") / name
    yield sdk / "libs/hardware/BoardConfig/include/SquidPanel.h", Path("include/SquidPanel.h")
    # The T5S3's waveform tables for LovyanGFX (stubs/lilygo_lgfx_extra.cpp compiles them); the header goes beside the
    # library's.
    yield sdk / T5S3 / "include/ED047TC2Waveform.h", Path("include/ED047TC2Waveform.h")
    yield sdk / T5S3 / "src/ED047TC2Waveform.cpp", Path("t5s3/ED047TC2Waveform.cpp")


def sync_file(source: Path, target: Path) -> None:
    data = source.read_bytes()
    if target.exists() and target.read_bytes() == data:
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(data)


def stage(sdk: Path, root: Path) -> None:
    """Copies the SDK's files under root, so the recording bus can stand in src/bus/. Only what changed is written, and
    a staged file the SDK no longer has is removed: the objects' stamps (compile_object) decide what is rebuilt."""
    if not (sdk / LIB / "src/FreeInkDisplay.cpp").exists():
        sys.exit(f"run_sim.py: no {LIB} under {sdk}")
    wanted = {root / rel: source for source, rel in sdk_files(sdk) if source.exists()}
    wanted[root / "src/bus/EpdBus.h"] = SIM / "stubs/EpdBus.h"
    for folder in ("include", "src", "t5s3", "squid"):
        if (root / folder).exists():
            for item in (root / folder).rglob("*"):
                if item.is_file() and item not in wanted:
                    item.unlink()
    for target, source in wanted.items():
        sync_file(source, target)


def forgotten_variables(root: Path) -> str:
    """SquidDriver.cpp keeps its state in variables of its own file, which a case must find as after a reset:
    stubs/lilygo/SquidDriver.cpp puts them back one by one. Names the ones it does not know."""
    driver, cold = root / "src/driver/SquidDriver.cpp", SIM / "stubs/lilygo/SquidDriver.cpp"
    if not driver.exists():
        return ""
    names = [set(re.findall(r"\bg_\w+", re.sub("//.*", "", path.read_text()))) for path in (driver, cold)]
    return ", ".join(sorted(names[0] - names[1]))


def features(root: Path) -> list:
    """What the facade under test offers, read from its header (sim/Sim.h)."""
    header = (root / "include/FreeInkDisplay.h").read_text(errors="replace")
    return [f"-DSIM_HAS_SCRATCH_LEND={int('lendScratch(' in header)}",
            f"-DSIM_HAS_RESTORE_DISPLAYED_FRAME={int('restoreDisplayedFrame(' in header)}",
            f"-DSIM_HAS_PANEL_NEEDS_CHIP={int('panelNeedsChip(' in header)}"]


def headers_digest(*folders: Path) -> str:
    h = hashlib.sha1()
    for folder in folders:
        if folder.exists():
            for item in sorted(folder.rglob("*")):
                if item.is_file() and item.suffix in (".h", ".hpp"):
                    h.update(str(item.relative_to(folder)).encode())
                    h.update(item.read_bytes())
    return h.hexdigest()


class Build:
    """One executable. harness: a folder whose Sim.h and Ops.h come before this simulator's, for a host with a
    harness of its own over the same models, boards and stubs (Witch Reader's tools/display-sim)."""

    def __init__(self, root: Path, flavour: str, single: bool, harness: Path = SIM):
        defines, drivers = FLAVOURS[flavour]
        self.flavour, self.single = flavour, single
        self.buffers = "single" if single else "dual"
        self.name = f"{flavour}/{self.buffers}"
        self.out = root / f"obj-{flavour}-{self.buffers}"
        # stubs/<flavour>/, where there is one: its headers come before the shared stubs, its .cpp files are linked,
        # and a <Driver>Driver.cpp there is compiled for the driver's own (it includes that one).
        own = SIM / "stubs" / flavour
        self.flags = ["-O1", "-g", "-w", "-pthread", *SANITIZERS, "-DARDUINO=1",
                      f"-DSIM_FLAVOUR_{flavour.upper()}=1", *defines, *features(root),
                      *[f"-DSIM_DRIVER_{driver.upper()}=1" for driver in drivers],
                      *(["-I" + str(own)] if own.exists() else []), "-I" + str(SIM / "stubs"), "-I" + str(root),
                      "-I" + str(root / "include"), *(["-I" + str(harness)] if harness != SIM else []),
                      "-I" + str(SIM), "-I" + str(root / "src"),
                      "-I" + str(root / "squid/include"), "-I" + str(root / "squid/src")]
        if single:
            self.flags.append("-DEINK_DISPLAY_SINGLE_BUFFER_MODE=1")
        self.root = root
        self.sources = [root / "src/FreeInkDisplay.cpp"]
        self.sources += [root / f"src/driver/{d}Driver.cpp" for d in drivers if not (own / f"{d}Driver.cpp").exists()]
        self.sources += [root / extra for d in drivers for extra in DRIVER_SOURCES.get(d, ())]
        self.sources += sorted(own.glob("*.cpp"))
        extra = SIM / "stubs" / f"{flavour}_extra.cpp"
        if extra.exists():
            self.sources.append(extra)
        # The library's objects read the stubs and the staged SDK; main.cpp reads the models and boards too.
        self.lib_headers = headers_digest(SIM / "stubs", root / "include", root / "src", root / "t5s3", root / "squid")
        self.sim_headers = self.lib_headers + headers_digest(harness, SIM)
        self.exe = self.out / ("sim" + (".exe" if os.name == "nt" else ""))


def compile_object(cxx: str, build: Build, source: Path, headers: str = "") -> str:
    """Compiles one source unless its stamp says nothing it reads has changed. Returns an error text, or ""."""
    build.out.mkdir(parents=True, exist_ok=True)
    obj = build.out / (source.stem + ".o")
    stamp = obj.with_suffix(".stamp")
    headers = headers or build.lib_headers
    # squid is C, with initializers C++ does not take.
    language = ["-x", "c", "-std=gnu11"] if source.suffix == ".c" else ["-std=c++17"]
    flags = [*language, *build.flags]
    text = source.read_bytes()
    # A source that includes another one of the SDK's (a driver's own file, a table): that one counts as well.
    for name in re.findall(rb'^#include "([^"]+\.cpp)"', text, re.M):
        text += (build.root / name.decode()).read_bytes()
    digest = hashlib.sha1((cxx + " ".join(flags) + headers).encode() + text).hexdigest()
    if obj.exists() and stamp.exists() and stamp.read_text() == digest:
        return ""
    done = subprocess.run([cxx, *flags, "-c", str(source), "-o", str(obj)], stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, errors="replace")
    if done.returncode:
        return f"{build.name}: {source.name} does not compile\n{done.stdout}"
    stamp.write_text(digest)
    return ""


def link(cxx: str, build: Build, main: Path = SIM / "main.cpp") -> str:
    objects = [str(build.out / (s.stem + ".o")) for s in build.sources]
    obj = build.out / (main.stem + ".o")
    error = compile_object(cxx, build, main, build.sim_headers)
    if error:
        return error
    done = subprocess.run([cxx, *build.flags, str(obj), *objects, "-o", str(build.exe)], stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, errors="replace")
    return f"{build.name}: link failed\n{done.stdout}" if done.returncode else ""


def run(build: Build, rest: list):
    done = subprocess.run([str(build.exe), *rest], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                          errors="replace")
    return done.returncode, done.stdout


def sanitizer_findings(lines: list) -> list:
    """The first lines of every sanitizer finding: what it was and where. A leak report lists one finding per
    allocation site, and the tail of the output shows only the last."""
    found = []
    for i, line in enumerate(lines):
        text = line.lstrip()
        if "runtime error:" in text:
            found.append(line)
        elif ("Sanitizer:" in text and "ERROR" in text) or text.startswith(("Direct leak", "Indirect leak")):
            found += lines[i:i + 5]
    return found[:80]


FAILURE = re.compile(r"^(CASE .*\| FAIL \||CONTRACT .*\| FAIL \||SELFTEST .*\| MISSED \||WALK .*\| failed [1-9]|"
                     r"SHRUNK |REPLAY .*\| FAIL)")


class Table:
    """A file of the simulator's lines that a run must reproduce: costs.txt from the COST lines, capabilities.txt
    from the CAPS lines. A line is "flavour | buffers | board | <name> | <value...>"; the first four fields key it."""

    def __init__(self, path: Path, tag: str, what: str, header: list):
        self.path, self.tag, self.what, self.header = path, tag, what, header

    def of(self, builds_output) -> dict:
        table = {}
        for build, output in builds_output:
            for line in output.splitlines():
                if line.startswith(self.tag + " "):
                    buffers, board, name, *value = [p.strip() for p in line[len(self.tag) + 1:].split("|")]
                    table[f"{build.flavour} | {buffers} | {board} | {name}"] = " | ".join(value)
        return table

    def read(self) -> dict:
        table = {}
        if self.path.exists():
            for line in self.path.read_text().splitlines():
                if line.strip() and not line.startswith("#"):
                    parts = [p.strip() for p in line.split("|")]
                    table[" | ".join(parts[:4])] = " | ".join(parts[4:])
        return table

    def write(self, table: dict) -> None:
        lines = [f"# {line}" if line else "#" for line in self.header]
        lines += [f"{key} | {value}" for key, value in sorted(table.items())]
        with open(self.path, "w", encoding="utf-8", newline="\n") as out:  # the same bytes from every host
            out.write("\n".join(lines) + "\n")

    def compare(self, builds_output, builds) -> bool:
        """True when this run reproduced the file, for the flavours and buffer modes it ran; else prints the change."""
        got = self.of(builds_output)
        ran = {f"{b.flavour} | {b.buffers} |" for b in builds}
        want = {k: v for k, v in self.read().items() if any(k.startswith(r) for r in ran)}
        changed = [(k, want.get(k, f"(not in {self.path.name})"), got.get(k, "(not run)"))
                   for k in sorted(set(want) | set(got)) if want.get(k) != got.get(k)]
        if not changed:
            return True
        print(f"{self.what} differ from {self.path.relative_to(ROOT)} ({len(changed)} lines):")
        for key, before, now in changed[:40]:
            print(f"  {key}: {before}  ->  {now}")
        print("  review the change, then: python libs/display/FreeInkDisplay/test/host/run_sim.py --bless")
        return False


TABLES = [
    Table(COSTS, "COST", "refresh costs", [
        "What each hand case costs the panel, per flavour, buffer mode and board: the refreshes it ran, in order",
        "(d differential, c clean, g gray, o other; W windowed) and the full-plane RAM writes. A change here is",
        "a FAST that became a HALF, or a plane written twice: review it, then",
        "  python libs/display/FreeInkDisplay/test/host/run_sim.py --bless",
        "flavour | buffers | board | case | refreshes | planes"]),
    Table(CAPABILITIES, "CAPS", "capability answers", [
        "What the facade answers on each board in each state the capability contract reaches (sim/Contract.h): a",
        "capability a change gains or loses shows here. The Sticky lost absolute grayscale once and no test saw it",
        "(70102f0c). Review the change, then",
        "  python libs/display/FreeInkDisplay/test/host/run_sim.py --bless",
        "flavour | buffers | board | state | answers"]),
]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--sdk", default=str(ROOT))
    parser.add_argument("--tag", default="tip")
    parser.add_argument("--flavour", default=",".join(FLAVOURS))
    parser.add_argument("--buffers", default="dual,single")
    parser.add_argument("--no-costs", action="store_true")
    parser.add_argument("--bless", action="store_true")
    parser.add_argument("--build-only", action="store_true")
    parser.add_argument("--verbose", action="store_true")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 4)
    parser.add_argument("rest", nargs="*")
    args = parser.parse_args()
    flavours = [f for f in args.flavour.split(",") if f]
    unknown = [f for f in flavours if f not in FLAVOURS]
    if unknown:
        parser.error(f"unknown flavour(s) {', '.join(unknown)}; known: {', '.join(FLAVOURS)}")
    modes = [m for m in args.buffers.split(",") if m]
    if any(m not in ("dual", "single") for m in modes):
        parser.error("--buffers takes dual, single or both")
    sdk = Path(args.sdk).resolve()
    selective = {"--board", "--no-cases", "--no-contract", "--replay", "--trace"} & set(args.rest)
    compare = not (args.no_costs or selective or sdk != ROOT or args.build_only)
    if args.bless and (selective or sdk != ROOT):
        parser.error("--bless takes a full run of this tree")

    root = ROOT / ".cache" / "display-sim" / args.tag
    stage(sdk, root)
    forgotten = forgotten_variables(root) if "lilygo" in flavours else ""
    if forgotten:
        sys.exit(f"run_sim.py: SquidDriver.cpp keeps {forgotten}: "
                 f"put it back in {SIM / 'stubs/lilygo/SquidDriver.cpp'}")
    cxx = os.environ.get("CXX", "c++")
    builds = [Build(root, f, m == "single") for f in flavours for m in modes]
    started = time.monotonic()
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        errors = [e for e in pool.map(lambda job: compile_object(cxx, *job),
                                      [(b, s) for b in builds for s in b.sources]) if e]
        if not errors:
            errors = [e for e in pool.map(lambda b: link(cxx, b), builds) if e]
        if errors:
            print("".join(errors))
            print("display sim: build failed")
            return 1
        if args.build_only:
            print(f"display sim: {len(builds)} builds")
            return 0
        built = time.monotonic()
        results = list(pool.map(lambda b: (b, *run(b, args.rest)), builds))
    print(f"display sim: built in {built - started:.0f} s, ran in {time.monotonic() - built:.0f} s")

    failed, tables_differ = 0, False
    for build, code, output in results:
        lines = output.splitlines()
        boards = sum(1 for line in lines if line.startswith("BOARD "))
        bad = [line for line in lines if FAILURE.match(line)]
        status = "ok" if code == 0 else "FAIL"
        print(f"{build.name}: {status} ({boards} boards)")
        for line in lines if args.verbose else bad:
            print("  " + line)
        if code != 0 and not bad:
            print("  " + "\n  ".join(sanitizer_findings(lines) or lines[-15:]))
        failed += code != 0

    outputs = [(b, o) for b, _, o in results]
    for table in TABLES:
        if args.bless:
            table.write(table.of(outputs))
            print(f"display sim: {table.what} written to {table.path.relative_to(ROOT)}")
        elif compare and not table.compare(outputs, builds):
            tables_differ = True

    if failed or tables_differ:
        what = [f"{failed} of {len(builds)} builds failed"] if failed else []
        what += ["refresh costs or capability answers differ"] if tables_differ else []
        print("display sim: " + ", ".join(what))
        return 1
    print(f"display sim: all {len(builds)} builds passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
