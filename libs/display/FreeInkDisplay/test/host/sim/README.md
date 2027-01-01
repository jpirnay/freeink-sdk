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
drivers it links (`FLAVOURS` in `run_sim.py`): `c3` (X4 and X3), `x4pro`, `x4c`, `picco`, `sticky`, `murphy`,
`eego_a4`, `lilygo` (the T5S3 with SQUID) and `lilygo_lgfx` (the same board with LovyanGFX). Each is built twice, with
and without `EINK_DISPLAY_SINGLE_BUFFER_MODE`. Builds go to `.cache/display-sim/` and are rebuilt per object when what
that object reads changes. A first build takes about 75 s on 8 threads (Windows, no sanitizers), a run with nothing to
build about 28 s, and a run after one edited driver or the facade about 35 s.

Arguments after `--` go to the simulator: `--walks N` (default 50), `--len L` (14), `--seed S` (1067), `--board SUBSTR`,
`--no-cases` (no self-tests and hand cases), `--no-contract` (no capability contract), `--power-down` (every walk starts
with `PowerDownOn`), `--trace CASE`, `--replay SEQ`, `--shrinks N`. `--no-cases --walks 0` runs the contract alone.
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
| Chip | chip-driven panel | only where the chip scans and powers the panel itself (SQUID): the image written while a refresh still reads it, a refresh or the panel's rest with the supplies off, a FULL from a picture the panel does not show, edges driven for the other background, `panelNeedsChip()` saying no with the panel at work or powered, `deepSleep()` leaving it so. |
| P1-P5 | protocol | the driver sent its commands in an order the controller's sheet rules out ("The protocol checker" below). |
| C5 | gray left | (soft) a B/W push left pixels on a gray tone. Counted, never a failure. |

A verdict that rests on a model assumption no unit at hand has checked is not UNVERIFIED: the model names the
assumption (`assumed` in `Model.h`) and the run lists it per board on an `ASSUMED` line. Today only the Picco's YRD,
OPM and DEPG panels do (A-PICCO-1, A-PICCO-3, `models/Picco.md`).

**Self-tests.** Every check must catch a fault injected behind the facade, on every board, or the run fails
(`SELFTEST ... MISSED`): the glass changed (C1, and C2 at the next differential refresh), the facade's kept frame
corrupted (C3, C4), the facade made to forget inside an idle call (I6), an unknown command (UNVERIFIED), every plane
inverted on the bus, every BUSY check after a long operation removed (protocol). `n/a` where the board cannot show it
(no differential FAST, no kept frame in single-buffer mode, no bus on the T5S3). With SQUID two more: the image written
while the refresh reads it, and the panel powered behind the driver's back.

## What it runs

Each sequence starts from a page shown with a HALF. The operations (`Ops.h`) use the facade the way
`FreeInkDisplay.h` says a host may: a `WriteBufferHolds::DisplayedFrame` word only where nothing was drawn since, a seed
or the fast-diff opt-in only where `secondaryHoldsFrameOnScreen()`, a refresh finished before drawing into a buffer it
still reads. So a failure is the facade's or a driver's, not the sequence's: pushes in each mode, async and deferred
finishes, the trigger/complete split, the gray pass and its aborts, a dithered picture with its gray (on white dots
as well as on black ones, which text never has), the gray frame, one-pass text and
its mask given up, overlays through
`restoreDisplayedFrame()` and `syncWriteBufferFromActive()`, borrows (quiet, drawing, pushing, during a refresh),
`lendScratch`/`endScratchLend` both ways, release/realloc of the secondary and of all buffers, the build-storage lend,
seeding, inversion, `requestResync`, `powerOffBetweenFrames`, and idle calls. Deep sleep with a wake (`begin()` again,
then the page redrawn and pushed FAST, the request that leans most on the controller's RAM) runs in its hand case only:
a device wakes by rebooting into a fresh facade, so the walks do not chain it with other calls. No sheet says whether
controller RAM survives deep sleep, and the SDK assumes it does not (`FreeInkDisplay::deepSleep`). So at the sleep
command every model fills its RAM planes with fixed noise, while the glass keeps its image: a facade or driver path that
reads a plane from before the sleep drives from noise and fails C2. A gray pass with no
`cleanupGrayscaleWithPreviousBuffer()` after it runs in its hand cases only too (`gray-no-cleanup`,
`picture-no-cleanup`): an app may leave it out, and the next refresh must then not start from the gray planes.

- **Hand cases** (`main.cpp`): Witch Reader #1067's L1 to L4 at the facade, and one case per contract a host leans on.
  The fixes `f351f092` (L1) and `b2a27d62` (L3, L4) name them.
- **Hand cases of a panel the chip drives** (`chipCases()`), and operations of the same shape in the walks: a power-off
  asked for during the panel's rest, a rest cut short by the next turn, half a minute without a refresh, the panel
  powered ahead of a turn, a supply that refuses the power-off, a scan that breaks off once or twice, a VCOM reading, a
  wake that does not find the supply (hand case only), 16-level pictures. The driver's own task goes on beside the
  host: a thread that takes strict turns with it, so every run of a sequence is the same (`stubs/lilygo/SimRtos.h`).
- **Walks**: `--walks` random sequences per board from a fixed seed, each failure shrunk to a short sequence printed
  as a replay line (`SHRUNK <board> | xN | <sequence> | <first violation>`). Run it again with `--board <board>
  --replay <sequence>`. A walk chains calls no host may chain in that order: a shrunk sequence is a statement about the
  facade's contract, to be triaged against `FreeInkDisplay.h`.
- **Refresh costs** (`costs.txt`): for each hand case, flavour, buffer mode and board, the refreshes the panel ran
  (`d` differential, `c` clean, `g` gray, `o` other, `W` windowed) and the full-plane RAM writes. A change is a FAST
  that became a HALF, or a plane written twice: the glass is right and the turn is slower, which C1 and C2 cannot see.
  The run fails on a difference; review it, then `run_sim.py --bless`.

## The capability contract

What a driver answers about itself has to match what the facade entry that answer gates then does (`Contract.h`).
The checks run in each state the board reaches: B/W pages, a gray overlay on the glass, an absolute gray image on the
glass, inverted output. They share one device per state; a check that changed anything (a bus write, a refresh, the
glass, a claim, a canvas lent, allocations refused, a failure) hands the next check a fresh device. A refusal that
passes changed nothing, so the sharing costs no isolation, and it keeps the contract to a few seconds of the run. The
rules:

| Rule | Holds when |
|---|---|
| Refuse | the answer is no, or the rectangle is empty or leaves the panel: the entry returns false (or null), sends nothing on the bus, runs no refresh, leaves the glass as it was and drops none of `displayedFrame()`, `oldPlaneCurrent()` and the single-buffer shadow |
| Push | the answer is yes: the entry returns true and the panel ran a refresh |
| Report | an entry with no question to ask first: it returned true when, and only when, the panel ran a refresh |

| Check | Entry | Rule |
|---|---|---|
| `descriptors` | `grayscaleCapabilities()`, driver and facade, every mode | an unsupported mode returns the default descriptor (`docs/grayscale-capabilities.md`) |
| `grayscale-window` | `displayGrayscaleWindow()` | Push or Refuse by `canUpdateGrayscaleWindow()` |
| `grayscale-window-bad`, `retained-overlay-bad`, `window-bad` | the three window entries with six bad rectangles | Refuse |
| `retained-overlay`, `retained-restore` | `displayRetainedGrayscaleOverlay()` | Report |
| `gray16` | `displayGray16Image()` | Push or Refuse by `supportsGray16Image()` |
| `gray8-canvas` | `borrowGray8Canvas()`, `displayGray8Canvas()` | a canvas lent where `grayLevels()` is above 4 and only there; the loan sends nothing; then Push or Refuse |
| `gray16-no-memory`, `gray8-canvas-no-memory` | the same with every PSRAM allocation refused | Report (`2ec95814`) |
| `one-pass-mask` | `beginOnePassMask()`, `displayOnePassFrame()` | null is allowed (the frame on screen not known) and is a Refuse; a mask ends in a refresh |
| `base-overlay`, `base-absolute` | `displayGrayscaleBase(mode)` and the pass it opens, after B/W pages and inverted (a host cleans a gray image up first) | Push or Refuse by `grayscaleCapabilities(mode)`; a Combined base refreshes at `displayGrayBuffer()` |
| `gray-pass-refused` | a host's overlay pass where the answer is no | no refresh, the glass keeps its page (`f7efc61b`) |
| `lab-frame` | `displayLabFrame()`, after B/W pages and inverted | Report |

A line per check, `CONTRACT <board> | <state> | <check> | ok/FAIL/allowed | <answer> | <what broke>`. A deviation
that is deliberate goes in `allowances()` with its reason and prints `allowed`; there is none.

**Capabilities** (`capabilities.txt`): every answer the facade gives, per flavour, buffer mode, board and state. A
change gains or loses a capability there, which no other check sees: the Sticky lost the absolute grayscale PR #40
had enabled, and `70102f0c` restored it so that hosts could select absolute cover and sleep images again. The run
fails on a difference; review it, then `run_sim.py --bless`.

Coverage today: only the EEGO A4 answers yes to `canUpdateGrayscaleWindow()` (after a gray overlay), and no board
reaches `displayRetainedGrayscaleOverlay()`'s push in these states, so those two are judged on the refusal side
almost everywhere.

**Acceptance** (2026-12-16, every flavour, dual buffer). On `witchhunt` `ece77f93` the contract failed on all 16
builds: `window-bad` everywhere (the facade forgot the frame, and every driver but the SSD1677 ran a whole-panel
FAST), and `gray8-canvas`, `gray16-no-memory` and `lab-frame` where the driver refused (the facade dropped its claims
before asking). `b38dc254` and `4acebbc8` fix those. With the fixes, each of these put back on a scratch copy fails:

| Put back | Fails |
|---|---|
| `2ec95814`: the UC8179 ignores a refused 16-level push | `gray8-canvas-no-memory` on `x4pro-uc8179`, three states |
| `70102f0c`: the Sticky's SSD1677 config without absolute grayscale | `capabilities.txt`, both Sticky boards |
| the facade's `grayAllowed()` gate in `displayGrayBuffer()` removed | `gray-pass-refused` on six X4 Pro and Sticky boards |

## The protocol checker

What each controller's sheet asks of the order of commands, judged on what the driver sends (`Protocol.h`), on every
board with a controller on the recorded bus. Each model names its command set (`PanelModel::commandSet()`): SSD1677,
SSD2677, or UltraChip (the UC8179c, the UC8253c, and the UC8279, which has no sheet here and is judged as its UC8179c
sibling, whose command numbers its drivers follow).

| Rule | Fails when | Source |
|---|---|---|
| P1 busy | a command goes out after one that starts a long operation, before the driver looked at BUSY or reset the controller. SSD1677: SW reset, HV and VCI detection, master activation, the auto RAM writes. UltraChip: POF, PON, DRF, AUTO. SSD2677: POF, PON, DRF | SSD1677 p. 9; UC8179c p. 46; UC8253c p. 47; SSD2677 p. 14 |
| P2 transaction | a command or data goes through `cmd()`/`data()` while a transaction is open, or a BUSY wait runs inside one | the X3 gray deadlock, `c2d711a0` |
| P3 power | UltraChip: a PON with the rails up (no BUSY edge, the wait runs out its ceiling), or a DRF with them off | `ed391067` (an X3 log); UC8179c p. 15 |
| P4 sleep | anything after deep sleep before a hardware reset | SSD1677 p. 24; UC8179c p. 17, 52; UC8253c p. 20; SSD2677 p. 20 |
| P5 clock | the SPI clock is above the sheet's 20 MHz write limit | SSD1677 p. 6; SSD2677 p. 5; UC8179c p. 3; UC8253c p. 3 |

Pages are the printed numbers of the sheets in Witch Reader's `docs/vendor/`.

The recording bus (`stubs/EpdBus.h`) gives each write the BUSY checks and resets since the one before, and whether it
went out inside a transaction. A BUSY check is a wait, the settle the real bus runs before any write that follows a
`cmdNoWait()` (`EpdBus::transaction()`), or a poll that found the panel idle. After a long operation BUSY reads busy for
two polls, then idle, so a driver that only looks whether the operation started sees it running and has to wait before
its next command. A driver that resets the controller through its own GPIO (the EEGO A4, the Sticky's SSD2677) is seen
through the reset pin (`stubs/Arduino.h`).

Not checked, on purpose: the commands the sheets list as pulling BUSY for a short internal step, the SSD1677's LUT
write (p. 31) and the UltraChip's DSP, TRES, PTL and LUTOPT (UC8179c p. 46). No driver waits after them, no sheet gives
the step's length, and no failure has been traced to one. RAM windows and write lengths are the models' to judge
(UNVERIFIED), rectangles the contract's.

A line per board, `PROTOCOL <board> | <command set> | spi <Hz>, limit <Hz> | ok/allowed/FAIL`. A deviation that is
deliberate goes in `protocolAllowances()` with its reason and prints `allowed`: the X4's SSD1677 at 40 MHz, set by
`FREEINK_X4_OVERCLOCK_SPI`, which Witch Reader builds its X4 with and the `c3` flavour mirrors.

**Acceptance** (2026-12-17, `run_sim.py --sdk` on scratch copies of this tree with one fix taken out). The tip passes
every rule on every board, and the self-test is caught on every board with a controller. Each of these fails:

| Put back | Fails |
|---|---|
| `ed391067`: the X3's UC8253 driver powers on before every refresh, rails up or not | P3 on `x3-uc8253`, every hand case |
| `fc3d764d`: the UltraChip clock cap removed | P5 on `x4-uc8179` and `x4-uc8279`, which take the X4 profile's 40 MHz |
| `c2d711a0`: the UC8279's strip write without its `txn.end()` | P2 on `x3-uc8279`, `gray-strips` |
| `eae707ac`: the gray cleanup without `syncPendingAsync()` | P1 in `deferred-gray` on 18 boards in dual-buffer mode: every SSD1677 board, the X3's two drivers, and the X4, X4 Pro and X4 Classic UC8279 |

Not caught, and why: `3c6e110b` (an SSD gray activation that also powers down smears the grays: waveform quality,
which nothing here judges); `6602a31d` (the SSD1677's guard against an empty window: the facade drops one before any
driver sees it, `b38dc254`, and the contract's `window-bad` checks that); `ff297807` (the X4 Pro at 10 MHz, below the
sheet's limit); `6143da08` and `dd79e58d` (waits with no bound: the simulator keeps no time on the bus).

## Acceptance

Run on the parents of the fixes it is meant to catch (`--sdk` pointed at `git archive <commit>^`), 2026-12-16,
flavour `c3`, dual buffer, hand cases:

| Tree | Fails |
|---|---|
| `e9fc76bd`, the parent of `f351f092` | L1 (gray pass after a quiet borrow) on all four X4 SSD1677 boards and both X3 controllers; L2 to L4 on the two X4s whose FAST needs a host frame; `release-all` on all four X4s |
| `9ae3d64e`, the parent of `b2a27d62` | L1 passes (`f351f092` is in); L2 to L4 on the two X4s whose FAST needs a host frame; `release-all` on all four X4s |

The tip (`witchhunt`, `340385f3`) passes every hand case on every board.

For SQUID, whose faults are of another kind, `models/T5S3Squid.md` has a list of its own.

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
| `models/SquidModel.h` | T5S3 (no controller: squid's own record of the panel) | `models/T5S3Squid.md` |
| `models/LgfxEpdModel.h` | T5S3 with LovyanGFX (its software diff) | `models/T5S3.md` |

The board profiles come from a hand stub, `stubs/BoardConfig.h`, which restates only the fields the drivers read. The
real `BoardConfig.h` brings the GPIO-hold, ROM-print and Metalio board surface, whose stubs clash with the GPIO fake the
register reads go through (`stubs/Arduino.h`); the build matrix (`tools/test/build_matrix.py`) compiles the real header
for every device. A profile the stub gets wrong goes unseen here.

## What it does not cover

- Black, white and "on a tone": no gray levels, waveform quality, DC balance, temperature (except the T5S3's bank),
  or VCOM. Of busy timing and power sequencing only what the protocol checker states: that BUSY was looked at, not for
  how long, and the UltraChip's PON and DRF against its power state. OTP waveform contents are in no sheet; what they
  do comes from the drivers' records and the device checks in the notes.
- Not in the operations (the walks): window refreshes (`displayWindow`, `displayGrayscaleWindow`), the 16-level and
  gray8 canvas paths (but with SQUID, `Picture16`), accent planes, a failed allocation. The capability contract calls the window and canvas entries
  and refuses allocations, once each per state; it judges what they send and return, not the glass they leave.
- Deep sleep loses the RAM planes only. The LUTs a driver uploaded and the other registers stay as they were, and a
  wake runs only in the sleep-wake hand case.
- Every refresh completes before the next call, except through the calls meant to overlap one, and with SQUID, whose
  task the host overtakes as on the device.
- Of SQUID, what is under its display object: the drawing engine, the scan, the power supply and the I2C bus. Its own
  tests cover the first two (`libs/display/squid/test`).
