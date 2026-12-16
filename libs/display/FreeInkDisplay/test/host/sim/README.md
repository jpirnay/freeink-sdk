# Display simulator

The facade (`FreeInkDisplay.cpp`) and every panel driver a firmware env links, compiled for the host over models of
each controller's RAM planes and of the glass. After every facade call the harness feeds the model what the driver put
on the bus and checks that the host, the facade and the panel agree on what the panel shows. It catches a wrong
refresh baseline (a ghost) before a device shows it. It cannot judge waveform quality.

Taken from Witch Reader's `tools/display-sim` (its #1067 review, 2026-12-09 to 2026-12-15): the models, boards and
stubs are that tree's. The harness and the operations are new and state the SDK's contract rather than the app's call
sites. The app's simulator keeps its own layer (its HAL, its call sites, its app variants) and is meant to take the
models from here.

## Running it

```bash
python libs/display/FreeInkDisplay/test/host/run_sim.py                     # every flavour, dual and single buffer
python tools/test/run.py FreeInkDisplay:sim                                 # the same, as a suite
python libs/display/FreeInkDisplay/test/host/run_sim.py --flavour c3 --buffers dual -- --board pp-off --walks 500
python libs/display/FreeInkDisplay/test/host/run_sim.py --flavour x4pro -- --board x4pro-ssd1677-pp-on \
    --replay PageFast:84,SeedRed:179,PowerOff:168,BorrowQuiet:113,PageFastDeferred:206 --verbose
python libs/display/FreeInkDisplay/test/host/run_sim.py --sdk /path/to/other/tree --tag other   # an older SDK
```

A flavour is one firmware env: the `-D` set its `platformio.sample.ini` section compiles the library with and the
drivers it links (`FLAVOURS` in `run_sim.py`): `c3` (X4 and X3), `x4pro`, `x4c`, `picco`, `sticky`, `murphy`, `eego_a4`,
`lilygo`. Each is built twice, with and without `EINK_DISPLAY_SINGLE_BUFFER_MODE`. Builds go to `.cache/display-sim/`
and are rebuilt per object when what that object reads changes. A first build takes about 75 s on 8 threads (Windows,
no sanitizers), a run with nothing to build about 26 s, and a run after one edited driver or the facade about 35 s.

Arguments after `--` go to the simulator: `--walks N` (default 50), `--len L` (14), `--seed S` (1067), `--board SUBSTR`,
`--no-cases`, `--power-down` (every walk starts with `PowerDownOn`), `--trace CASE`, `--replay SEQ`, `--shrinks N`.
`run_sim.py --verbose` prints every line, not only failures.

## The checks

After every call, against the glass the model keeps (`Sim.h`):

| | Check | Fails when |
|---|---|---|
| C1 | glass | after a push, the glass is not the frame the host pushed (its complement while inverted). Pixels on a gray tone are not judged. |
| C2 | baseline | a differential refresh diffs against an old plane that is not what the glass shows: the ghost. |
| C3 | write buffer | `restoreDisplayedFrame()` said yes, or `syncWriteBufferFromActive()` copied the frame `displayedFrame()` named, and the write buffer is not the frame on the glass; or `lendScratch(WriteBuffer)` changed the write buffer. |
| C4 | record | `displayedFrame()` is not null and is not the frame on the glass. |
| I6 | idle | a call that changes no host buffer and not the glass loses `displayedFrame()` or `oldPlaneCurrent()` (`e9fc76bd`). |
| UNVERIFIED | | the model met a refresh or a command it cannot interpret (`unknownWaveforms`, `warnings` in `Model.h`). No verdict is possible, so the run fails: teach the model. |
| C5 | gray left | (soft) a B/W push left pixels on a gray tone. Counted, never a failure. |

A verdict that rests on a model assumption no unit at hand has checked is not UNVERIFIED: the model names the
assumption (`assumed` in `Model.h`) and the run lists it per board on an `ASSUMED` line. Today only the Picco's YRD,
OPM and DEPG panels do (A-PICCO-1, A-PICCO-3, `models/Picco.md`).

**Self-tests.** Every check must catch a fault injected behind the facade, on every board, or the run fails
(`SELFTEST ... MISSED`): the glass changed (C1, and C2 at the next differential refresh), the facade's kept frame
corrupted (C3, C4), the facade made to forget inside an idle call (I6), an unknown command (UNVERIFIED), every plane
inverted on the bus. `n/a` where the board cannot show it (no differential FAST, no kept frame in single-buffer mode,
no bus on the T5S3).

## What it runs

Each sequence starts from a page shown with a HALF. The operations (`Ops.h`) use the facade the way
`FreeInkDisplay.h` says a host may: a `WriteBufferHolds::DisplayedFrame` word only where nothing was drawn since, a seed
or the fast-diff opt-in only where `secondaryHoldsFrameOnScreen()`, a refresh finished before drawing into a buffer it
still reads. So a failure is the facade's or a driver's, not the sequence's: pushes in each mode, async and deferred
finishes, the trigger/complete split, the gray pass and its aborts, the gray frame, one-pass text, overlays through
`restoreDisplayedFrame()` and `syncWriteBufferFromActive()`, borrows (quiet, drawing, pushing, during a refresh),
`lendScratch`/`endScratchLend` both ways, release/realloc of the secondary and of all buffers, the build-storage lend,
seeding, inversion, `requestResync`, `powerOffBetweenFrames`, and idle calls.

- **Hand cases** (`main.cpp`): Witch Reader #1067's L1 to L4 at the facade, and one case per contract a host leans on.
  The fixes `f351f092` (L1) and `b2a27d62` (L3, L4) name them.
- **Walks**: `--walks` random sequences per board from a fixed seed, each failure shrunk to a short sequence printed
  as a replay line (`SHRUNK <board> | xN | <sequence> | <first violation>`). Run it again with `--board <board>
  --replay <sequence>`. A walk chains calls no host may chain in that order: a shrunk sequence is a statement about the
  facade's contract, to be triaged against `FreeInkDisplay.h`.
- **Refresh costs** (`costs.txt`): for each hand case, flavour, buffer mode and board, the refreshes the panel ran
  (`d` differential, `c` clean, `g` gray, `o` other, `W` windowed) and the full-plane RAM writes. A change is a FAST
  that became a HALF, or a plane written twice: the glass is right and the turn is slower, which C1 and C2 cannot see.
  The run fails on a difference; review it, then `run_sim.py --bless`.

## Acceptance

Run on the parents of the fixes it is meant to catch (`--sdk` pointed at `git archive <commit>^`), 2026-12-16,
flavour `c3`, dual buffer, hand cases:

| Tree | Fails |
|---|---|
| `e9fc76bd`, the parent of `f351f092` | L1 (gray pass after a quiet borrow) on all four X4 SSD1677 boards and both X3 controllers; L2 to L4 on the two X4s whose FAST needs a host frame; `release-all` on all four X4s |
| `9ae3d64e`, the parent of `b2a27d62` | L1 passes (`f351f092` is in); L2 to L4 on the two X4s whose FAST needs a host frame; `release-all` on all four X4s |

The tip (`witchhunt`, `340385f3`) passes every hand case on every board.

## Models and their evidence

Each model applies its controller's rule to the controller's RAM and never looks at what the host meant. The notes
list every command a model interprets and every assumption with the shortest device check. The datasheets they cite
(`docs/vendor/...`) are in Witch Reader's repository.

| Model | Boards | Notes |
|---|---|---|
| `models/Ssd1677Model.h` | X4, X4 Pro, X4 Classic, Sticky | file header; `models/SsdS3.md` |
| `models/PiccoModel.h` | Picco, four panels | `models/Picco.md` |
| `models/Ssd2677Model.h` | Sticky (newer units) | `models/SsdS3.md` |
| `models/X3Model.h` | X3, both drivers | `models/X3.md` |
| `models/UltraChipX4Model.h` | X4, X4 Pro, X4 Classic with a UC8179 or UC8279 | `models/UltraChipX4.md` |
| `models/MurphyA4Model.h` | Murphy, EEGO A4 | `models/MurphyA4.md` |
| `models/LgfxEpdModel.h` | T5S3 (no controller: LovyanGFX's software diff) | `models/T5S3.md` |

The board profiles come from a hand stub, `stubs/BoardConfig.h`, which restates only the fields the drivers read. The
real `BoardConfig.h` brings the GPIO-hold, ROM-print and Metalio board surface, whose stubs clash with the GPIO fake the
register reads go through (`stubs/Arduino.h`); the build matrix (`tools/test/build_matrix.py`) compiles the real header
for every device. A profile the stub gets wrong goes unseen here.

## What it does not cover

- Black, white and "on a tone": no gray levels, waveform quality, DC balance, temperature (except the T5S3's bank),
  VCOM, busy timing, or power sequencing. OTP waveform contents are in no sheet; what they do comes from the drivers'
  records and the device checks in the notes.
- Not in the operations: window refreshes (`displayWindow`, `displayGrayscaleWindow`), the 16-level and gray8 canvas
  paths, deep sleep and `begin()` again (the models do not lose RAM at a reset), accent planes, a failed allocation.
- Every refresh completes before the next call, except through the calls meant to overlap one.
