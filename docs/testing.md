# Testing FreeInk SDK

Run these commands from the repository root. Host tests use production code
with desktop adapters or hardware stubs; they do not require a device or PlatformIO.
You need a C/C++ compiler with C++17 support, Python 3, and a POSIX shell.

## Running the suites

```sh
python3 tools/test/run.py                                    # every suite, in parallel
python3 tools/test/run.py --changed-since origin/witchhunt   # the suites your change can affect
python3 tools/test/run.py FreeInkDisplay font                # by suite id, library or area
python3 tools/test/run.py --list                             # the suites, their needs, the libraries they build
```

`tools/test/run.py` (Python 3.11 or newer) runs the runners that `tools/test/suites.toml` lists, several at
once, each in its own `TMPDIR`. A suite ends PASS; FAIL (the runner exited non-zero); ERROR (it timed out,
or exited 0 without the success line the manifest gives it, so it tested nothing); or SKIP (a program,
Python module, environment variable or platform in its `needs` is missing, and the runner was not started).
Logs go to `.cache/host-tests/logs/`. Where ccache is installed (Linux, macOS), every runner's compiler goes
through it. Where ASan/UBSan do not link (MinGW), the runners get `SANITIZERS=` and build without them.

`--changed-since REF` picks a suite when the change, committed since `REF` or in the working tree, touches
its library, a library its runner names (see `--list`), or a file its `watches` patterns match. A change to
`tools/test/` picks every suite. Each suite gets `REF` in `HOST_TESTS_CHANGED_SINCE` and may narrow itself to
the change, as the build matrix does.

On Windows, run it from Git Bash with MSYS2's UCRT64 `bin` on `PATH`. Six suites skip there, each with its
reason: FreeInkBook, CatalogList, Rtc and BleKeyboardHost need a POSIX host; ProgressiveJpeg needs `cjpeg`,
`djpeg` and Pillow; the record-reservation harness needs `WOLFSSL_INTERNAL_SOURCE`.

CI (`.github/workflows/host-tests.yml`) runs every suite on Ubuntu on every pull request and push to
`witchhunt`, the runners that use ASan/UBSan with them, and with `--require-all`: a skip fails the run unless
`ci_allowed_skips` lists it. The display simulator runs in a job of its own beside the others (`display-sim`):
`run.py --exclude FreeInkDisplay:sim` leaves it out of the first.

Time limits, in `suites.toml`: the whole run should take at most 5 minutes in CI, and one suite at most a
minute. Over either, run.py warns, and CI shows a warning. They keep the suites you touched under a minute
locally (on a Windows machine with 4 cores, 8 threads: font 23 s, display 38 s, hardware 43 s, network
14 s; everything 98 s, before the build matrix joined). Compiling is nearly all of a suite's time: build independent variants in parallel, as `run_pro.py`
and the FreeInkFont runners do (`jobs.sh`).

A new runner (`libs/<area>/<Library>/test/host/run*.sh` or `run*.py`) needs an entry in `suites.toml` with
the line it prints on success; `run.py --check`, the first CI step, fails without one. A runner that adds
sanitizers reads them from `SANITIZERS`, with its own flags as the default when the variable is unset.

## Public headers: the build matrix

```sh
python3 tools/test/build_matrix.py                                  # every check, with c++
python3 tools/test/build_matrix.py device cap                       # some kinds
python3 tools/test/build_matrix.py --cxx clang++ --stdlib libc++    # as CI's second pass
python3 tools/test/build_matrix.py --list                           # the compiles, without running them
```

`tools/test/build_matrix.py` compiles the public headers (`libs/*/*/include/**`) with `-fsyntax-only
-Wall -Wextra -Werror` in the configurations a consumer can pick:

- **alone**: each header as the only include of a file, for the X4. A header that uses `int32_t` without
  `<cstdint>`, or a class from a header it does not include, fails here.
- **device**: all headers together, once per `FREEINK_DEVICE_*` flag `BoardConfig.h` knows.
- **env**: the configuration-dependent headers with the `-D` flags of each env in `platformio.sample.ini`.
- **cap**: the configuration-dependent headers for the X4 and the X4 Pro, with each `FREEINK_CAP_*` forced
  away from that device's default.

Each compile gets what an Arduino-ESP32 build of its device passes: `ESP_PLATFORM`, `ARDUINO_ARCH_ESP32`,
the `CONFIG_IDF_TARGET_*` of the device's MCU family (read from `BoardConfig.h`) and the sample ini's `[base]`
flags. The framework comes from declaration stubs in `tools/test/stubs/`, with the signatures of
arduino-esp32 3.3, ESP-IDF 5.5 and SdFat 2.3. A header that starts using a framework call the stubs do not
declare fails until you add the declaration, copied from the framework's own header. Three lists in the
script name the headers it treats differently, each with its reason: `EXCLUDED` (needs the consumer's code
or the epdiy submodule), `DEVICE_ONLY` (only some devices may include it) and `ALONE_ONLY` (never in one
file with the rest).

It cannot see link errors: a declaration whose definition is compiled out (the frontlight `park()` of
0f152912) only fails when a firmware links. Driver sources under `src/` and the ESP-IDF CMake files are not
in it either.

It runs as the `tools:build-matrix` suite, picked by `--changed-since` whenever a public header or the
sample ini changes; then, with `--changed-since`, the alone check takes only the changed headers and those
that include them. CI runs it whole, then again with clang and libc++. On the Windows machine above, the
whole matrix takes about a minute; with `--changed-since`, 33 s plus the headers your change can break.

## Serial transport

```sh
python3 libs/hardware/BoardConfig/test/host/run_serial.py
```

Checks that native USB Serial/JTAG output is serviced without a blocking flush,
and that UART, TinyUSB, Sticky's UART bridge, and simulator builds remain no-ops.
Device tests must also verify timely acknowledgements and intact transfer data.

## Paper Mono bring-up

```sh
python3 libs/hardware/BoardConfig/test/host/run_papermono_boot.py
```

Runs `PaperMonoBoard.h` against a model PMIC and IO expander. An expander that
misses its first probes after a PMIC restart must still come up within the boot
wait, whichever manager starts first. A failed setup must stay cached, so no rail
in use is switched off later, and the power button must keep working. A failed
expander read or mode write must not leave the touch controller in reset.

## UI, books, credentials, and input

```sh
sh libs/ui/FreeInkUI/test/host/run.sh  # runs twice: without and with FREEINK_UI_GRAY16
sh libs/book/FreeInkBook/test/host/run.sh
sh libs/book/ContentProtection/test/host/run.sh
sh libs/hardware/InputManager/test/host/run.sh
sh libs/hardware/InputManager/test/host/run_metalio.sh
sh libs/hardware/InputManager/test/host/run_chsc6x_touch.sh
sh libs/hardware/InputManager/test/host/run_button_hooks.sh
sh libs/hardware/InputManager/test/host/run_metalioplus_touch.sh
sh libs/hardware/InputManager/test/host/run_buffered_touch.sh
sh libs/hardware/InputManager/test/host/run_papermono.sh
sh libs/hardware/InputManager/test/host/run_chsc6x_touch.sh
sh libs/hardware/HapticManager/test/host/run.sh
```

The Paper Mono input suite disables touch and models PMIC click reports. It checks
that delayed polling does not lengthen clicks and that two-button Power chords
retain their hold duration, including clicks that overlap a chord.

The book suite also needs `zip`. It uses `sips` or ImageMagick's `convert` for
JPEG fixtures and optionally Pillow for progressive JPEG fixtures; the related
checks skip when those converters are unavailable. It builds layout tests for
the default, SMALL, and LARGE memory profiles. Build outputs go under the system
temporary directory.

## Progressive JPEG

```sh
python3 libs/assets/ProgressiveJpeg/test/host/run.py
```

Needs Pillow, `cjpeg` and `djpeg`. Decodes generated progressive JPEGs (4:2:0,
4:2:2, 4:4:4, grayscale, restart intervals, odd sizes) and compares the luma
with `djpeg -grayscale`; also checks that baseline files are refused and that
a truncated stream decodes without failing. Set `PJ_EXTRA_JPEGS` to a
colon-separated list of files to check real-world images too.

## Battery gauge

```sh
sh libs/hardware/BatteryMonitor/test/host/run.sh
```

Compiles `BatteryMonitor` and the real X3 board profile against a model BQ27220
that holds the Design Capacity load to TRM SLUUBD4A 6.1: key timing, CONFIG
UPDATE, checksummed Data Memory writes, and the X3's block re-select. Every
refused I2C transaction must still leave the gauge out of CONFIG UPDATE and
sealed, and the next start must finish the load. It also compiles the EEGO A4
profile against a model CW2015: the battery-profile check and upload sequence,
the voltage and percentage conversion, and the ADC fallback when no gauge
answers (swept across the ADC range through the profile's x1.559 divider).

The battery suite also covers Picco's SGM41562 status as a single register
snapshot, three-conversion ADC median, charging endpoint and completion state,
and the allocation-free `BatteryEstimate` presentation filter. The estimator
checks include unplug settling, low-voltage correction, failed samples, sleep
reconciliation and retained-state validation.
The flash-at-near-full regression covers a 4.340 V cell still reporting active
charging: its stock voltage estimate can reach 100% without inventing charger
completion. Lower voltage held on USB alone does not become full over time.
These are model checks; actual voltage calibration, charge termination and power
usage still need a Picco.

## Motion sensors

```sh
sh libs/hardware/Imu/test/host/run.sh
```

Compiles `Imu` with the Metalio EInk4 profile and every driver
(`FREEINK_IMU_ALL_DRIVERS`) against a model SC7A20H (and the QMI8658 and LSM6DS3
scaling; every raw reading must scale to the exact product rounded to the
nearest mg or mdps), once more with `FREEINK_CAP_IMU=0`, with the Metalio's own driver
alone (a QMI8658, LSM6DS3 or BMI270 that answers must be refused and get no
register write), and with
the Paper Mono profile against a model BMI270: `begin()` must only identify
the part, the first `wake()` or `read()` must stream the whole configuration
file through the INIT window in order with a longer bus timeout, a warm part
must skip the upload, and the board's axis flips apply. The model does not run
the configuration file, so the sensor's data path still needs a device.

## Fonts

```sh
sh libs/font/FreeInkFont/test/host/run.sh
sh libs/font/FreeInkFont/test/host/run_ligature.sh
sh libs/font/FreeInkFont/test/host/run_gpos.sh
sh libs/font/FreeInkType/test/host/run.sh
sh libs/font/FreeInkNoto/test/host/run.sh
```

Where the sanitizers do not link (MinGW), run the three without them:
`SANITIZERS= CC=gcc CXX=g++ sh <script>`.

Covers `FtFont::RenderOptions` (every `HintingMode` plus monochrome) against a
real bundled font, plus a minimal build with none of the three
`FREEINK_FONT_ENABLE_*` flags set to confirm existing consumers see no change
in output and unsupported requests are reported rather than silently degraded.

The FreeInkType suite needs fontTools, through `uv` or `PYTHON=/path/to/python`.
It compiles DejaVu Sans from TrueType and CFF outlines and compares every glyph with
stb_truetype at six sizes. It also checks tiles, buffer limits and refused glyphs, and
draws from damaged data under ASan/UBSan.

Covers `FtFont::ligature()`/`ligatureGlyphId()` (GSUB-based) against a real
bundled font: exact-value assertions for the five standard Latin ligatures,
the codepoint-vs-glyph-ID contract boundary, deinit()/re-init cache
invalidation, and a null-pointer safety check on `Gsub::LigatureGlyphId`.

Covers the GPOS and legacy kern table readers (FreeInkOpenType): both PairPos
formats, the `kern` feature under any script and its two tiers (latn's or
DFLT's lookups first, the other scripts' for the glyphs those leave out;
`SplitsKernByScript` against glyph lists and ranges), lookups adding up, the LookupFlag filtering GDEF feeds
(glyph classes, mark attachment classes and mark glyph sets) and whether a
font's kerning depends on it (`KernsByGdefClass`), the resolved-once API
against the per-call walk, malformed-table robustness, and on DejaVuSans the
resolved reader against the per-call one, the kern table reader against `FT_Get_Kerning`, and GDEF in
resident and streamed faces under the combined GPOS + GDEF stream budget.

## BLE HID host

```sh
sh libs/network/BleKeyboardHost/test/host/run.sh
```

Compiles `BleKeyboardHost` with `FREEINK_CAP_BLE_HID_HOST=1` against a fake
NimBLE and FreeRTOS layer, with the connection task on a real thread. Covers
report decode into key events, auto-reconnect, scanning and teardown order.
The fake has no radio, so pairing, link timing and memory use still need a
device.

## Frontlight driver

```sh
sh libs/hardware/FrontlightManager/test/host/run.sh
```

Compiles the Picco frontlight backend and real board profile against a register
model with a wake-settling interval. Covers the first nonzero brightness write,
off/on level restoration, warm/cool channels, slider updates without repeated
wake delays, and retry after a failed wake transaction. Sweeps brightness in both
directions at all 101 warmth settings, checking fine PWM steps, minimum and maximum
output, disabled channels at zero PWM, and restoration after off/on. The Metalio
E-INK 4 Plus suite checks the 10% duty cap, the vendor warm/cool mix, and that
every brightness from 1% to 100% gives a higher duty than the one before. Physical
light output and the actual controller settling time still require a device check.

```sh
sh libs/hardware/FrontlightManager/test/host/run_light_sleep.sh
```

Compiles the X4 Pro's LEDC backend with and without `FREEINK_FRONTLIGHT_LS` against a
stub of the IDF's LEDC driver and its sleep sub-mode references. Covers the clock a
25 kHz / 10 bit PWM takes (the crystal), that the clock is held up asleep only while the
light is lit, and `litThroughLightSleep()`. Whether the light flickers needs a device.

## Display drivers

```sh
python3 libs/display/FreeInkDisplay/test/host/run_bus.py
python3 libs/display/FreeInkDisplay/test/host/run_pro.py
python3 libs/display/FreeInkDisplay/test/host/run_uc8279.py
python3 libs/display/FreeInkDisplay/test/host/run_uc8279c_a4.py
python3 libs/display/FreeInkDisplay/test/host/run_uc8253_power.py
python3 libs/display/FreeInkDisplay/test/host/run_picco.py
python3 libs/display/FreeInkDisplay/test/host/run_e1001.py
```

These compile production drivers against recording buses. The Pro suite also
compiles the facade in single- and dual-buffer modes, checks every concrete driver
header against the shared interface, and verifies selected controller identity
independently of board metadata. The Picco suite builds the
SSD1677/SSD2677 drivers as a Picco and as a Sticky, including each board's
bit-banged panel probe. The checks cover transfer
sequences, grayscale uploads, refresh lifecycle, and power-state behavior for
the drivers included in each harness.

The Pro suite also replays the X4's SSD1677 writes into a model of its two RAM
planes and the glass (`replaySsd1677` in `test_pro.cpp`), with RAM ping-pong off
and on. Ping-pong swaps the two planes after every display-mode-2 update, as read
back on an X4: RED then holds the frame just shown and BW the one before. It
counts every FAST that starts while RED is not the frame on the
glass, and checks the facade's `oldPlaneCurrent()` against the model at each
step a test asks for it (`X4Rig::oldPlaneCurrent()`): where the facade says RED
holds the frame, the model's RED must be the frame last sent. Every case keeps
the baseline with ping-pong off and on, the legacy buffer lends included, and
states whether its last refresh read RED (a FAST) or ran as a HALF: a facade
change that trades one for the other has to update that case's expectation.
A recording driver (`ModelDriver`) checks what the facade hands a driver, and
where it seeds the plane, for each answer to `PanelDriver::fastBaseline()`. The suite builds with
`FREEINK_CHECK_LEND_STATEMENTS=1`, so `endScratchLend()` checks that word
against a digest of the framebuffer; no runner builds it with the check off.
The model leaves out gray tones, so it cannot judge a composed one-pass frame.

Where ping-pong reads on, the driver leaves RED to the controller
(`FastBaseline::OldPlaneKept`, `setTrustRamPingPong()`); the rig takes the trust as a
parameter, and the cases written before it run with it off, as a host can still
choose. `testTrustRamPingPong` runs the reader's paths with it on: a FAST writes
only the new frame, with or without the secondary, the baseline holds on a panel
that swaps the planes and breaks on one that does not, a plane the facade does not
know current is loaded from the secondary once, and a window refresh sends the
whole frame, since BW no longer holds the glass. A Witch Reader X4 on a camera stand
showed the swap and a glass as clean as with the host's writes (2026-12-11).

Each buffer model is built a second time with `FREEINK_PLANE_DIAGNOSTICS=1`, the
development diagnostics behind `readControllerPlane()`, `setRamPingPong()` and
`setTrustEvenIfOff()`, the fault a glass test must be able to show: the plane left
to the controller while ping-pong reads off. The X4's bit-banged reads
(`Ssd1677Driver::readStream()`) compile only for that board, so no host suite
builds them.

For the board-profile and display-probe regression test, follow the
[XteinkDetect host instructions](../libs/hardware/XteinkDetect/test/host/README.md).

### The display simulator

```sh
python3 libs/display/FreeInkDisplay/test/host/run_sim.py
```

The facade and the drivers of each firmware env (`c3`, `x4pro`, `x4c`, `picco`,
`sticky`, `murphy`, `eego_a4`, `lilygo` with SQUID, `lilygo_lgfx` with LovyanGFX),
dual and single buffer, over models of every controller's planes and of the glass. After each call it checks that the
glass is the frame pushed, that a differential refresh diffs against what the
glass shows, that `displayedFrame()` and a `restoreDisplayedFrame()` that says
yes are that frame, and that an idle call forgets nothing. It runs hand cases
(the #1067 crossings L1 to L4, and one case per contract a host leans on), 50
seeded random walks per board, each failure shrunk to a replay line, and a
self-test per check per board. The hand cases' refreshes and plane writes are
compared with `sim/costs.txt`, so a FAST that turns into a HALF fails the run
until someone reviews and blesses it. A model that cannot interpret a refresh
fails the run (UNVERIFIED) rather than guess. The capability contract checks,
on every board, that what a driver answers about itself matches what the facade
entry it gates then does: a no (or a rectangle off the panel) sends nothing and
forgets nothing, a yes ends in a refresh, a reported result is the truth. Every
answer is compared with `sim/capabilities.txt`, so a lost capability fails the
run the same way. The protocol checker (`sim/Protocol.h`) judges the order of
the commands every driver sends against its controller's sheet: nothing while
a refresh or a power step may still run unless BUSY was checked first, nothing
through `cmd()` inside an open transaction, no redundant UltraChip power-on and
no refresh with the rails off, nothing after deep sleep before a reset, and an
SPI clock within the sheet's 20 MHz. The simulator rebuilds each driver
singleton before every run, so it frees the buffers a driver keeps for life
first (`sim/KeptBuffers.h`): a LeakSanitizer report from a driver's allocation
means a new kept buffer to list there.
[sim/README.md](../libs/display/FreeInkDisplay/test/host/sim/README.md) has the
checks, the operations, the models' evidence and what it does not cover.

## Validation limits

Host suites cover only the code and configurations each harness compiles. Run
consumer firmware builds for affected device and capability combinations, then
validate relevant refresh quality, peripheral behavior, and sleep/wake on hardware.
This SDK supplies sample PlatformIO configurations; firmware entry points belong
to the consumer project.

When checking dead code, distinguish private implementation details from public
SDK APIs. A public method, board profile, compatibility wrapper, or capability-gated
driver can have no in-repository callers and still be used by downstream firmware.
Check references across all configurations before removing internal symbols, and
exclude vendored dependencies and generated assets from routine source cleanup.

## SecureNet bulk transfers

```sh
sh libs/network/SecureNet/test/host/run.sh
WOLFSSL_INTERNAL_SOURCE=/path/to/Arduino-wolfSSL/src/src/internal.c \
  python3 libs/network/SecureNet/test/host/test_record_reservation.py
```

The shell suite exercises HTTP control flow with scripted transports, including
reservation timing after the request, cancellation, and resumed transfers. The
Python harness compiles the production reservation/stop methods and the
consumer's pinned wolfSSL buffer functions with a bounded allocator, sanitizers,
and competing clients. It requires the consumer's verified input-retention and
empty-buffer-release patches. It covers both allocation failure before the fix
and retained medium/full records afterward; it does not perform TLS handshakes
or measure device heap. Consumers without `FREEINK_WOLFSSL_RETAIN_INPUT_BUFFER`
use ordinary on-demand record growth without proactive reservation. Reservations
use wolfSSL's own connection-owned buffer and allocator, with no global allocator
replacement or cross-client loan.

## Streaming JSON previews

```sh
sh libs/network/JsonSax/test/host/run.sh
```

Checks optional bounded string prefixes, unchanged default overflow handling,
continued parsing after long strings, and rejection of oversized keys under ASan/UBSan.

## Buffered Metalio touch

`run_buffered_touch.sh` compiles both Metalio profiles with ASan/UBSan. It
captures controller samples independently of UI updates and checks 1.2-second
UI stalls, ordered taps, original gesture timestamps, swipes/holds, single-sample
taps, bezel keys, overflow cancellation, screen-transition discard,
internal/PSRAM allocation failure, allocation placement, cleanup, and sampler
start/stop. The desktop task/queue adapters
cannot prove ESP32 scheduling, I2C contention or stack headroom.

## OPDS authentication

```sh
sh libs/network/Opds/test/host/run.sh
```

Requires host Expat headers and library. Runs the production OPDS client and
parsers with a scripted transport under ASan/UBSan. Covers guest-view catalogs
that need the login sent first, protected acquisitions, Basic challenge headers
and OPDS documents, rejected credentials, OAuth login/refresh (including after
a rejected first Basic), and cross-origin challenge rejection. Device
tests must still verify the consumer's download retry, cancellation, and heap.

## SD save recovery and USB Drive

```sh
sh libs/hardware/SDCardManager/test/host/run.sh
sh libs/hardware/UsbMassStorage/test/host/run.sh
```

The SD suite interrupts every save mutation and injects short writes, failed
sync/close, failed publication and failed recovery. It checks the previous
contents, unrelated files and successful retry. Its in-memory filesystem models
individual operations, so power interruption inside FAT sector updates still
requires device validation.

The USB suite runs production callbacks with a model card and USB stack. It
checks partial-sector writes and one multi-sector device call plus one checked
sync for each aligned write buffer. Invalid ranges and read/write/sync failures
latch `IoError` and reject subsequent I/O until a successful end/begin cycle.
It also checks failed-eject and shutdown retry, host suspend, teardown concurrent
with an active write, and rejection of a changed card capacity with restart
guidance followed by successful matching-capacity retry. Late callbacks must be
rejected before touching the card.

The checked write sync is retained because Arduino USBMSC exposes no
SYNCHRONIZE CACHE callback. Current SDCardManager transports use shared SPI
(which already stops each multi-sector write) or synchronous SDMMC, making this
sync a no-op. A future dedicated-SPI or buffered block device must finish each
USB write buffer before acknowledging it; deferring sync until eject would
weaken the write-through contract. Eject and teardown also check sync before
releasing storage ownership.

Real-device checks must include host sleep/resume, clean eject, slow writes and
SPI/SDMMC card flush failures.
