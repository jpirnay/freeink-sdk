# LilyGo T5S3 (SquidDriver over SQUID): evidence for the model

Board id `t5s3-squid`, flavour `lilygo`, env `lilygo_t5s3`. Files: `models/SquidModel.h`, `boards/T5S3Squid.h`,
`stubs/lilygo/`. The same board with LovyanGFX is `t5s3-lgfx` (`T5S3.md`).

Sources, cited by function:

- `D:` = `libs/display/FreeInkDisplay/src/driver/SquidDriver.cpp`
- `S:` = `libs/display/squid/src/display.c`
- `E:` = `libs/display/squid/include/squid/squid_engine.h`, with `src/core/engine.c`
- `B:` = `libs/hardware/BoardT5S3/src/LilyGoT5S3SquidPanel.cpp`

## What is real and what is stood in for

| Part | In the simulator |
|---|---|
| `SquidDriver.cpp` | real, with its task, its semaphores and its retries |
| squid's display object (S:) | real: which passes a refresh runs, when the panel is powered, the half minute the power stays on, the panel's rest, what a failure leads to |
| the drawing engine (E:) | stood in for: it compares the image with the record, reports the pass to the model and updates the record |
| the scan, the power supply, the I2C bus, the temperature, NVS | stood in for; the supply remembers what is switched on |
| FreeRTOS, `esp_timer` | `stubs/lilygo/SimRtos.h` |

The stand-ins implement squid's own headers, so a change of an interface stops the build. `SquidDriver.cpp` keeps its
state in variables of its file, which `stubs/lilygo/SquidDriver.cpp` puts back between cases and at a wake;
`run_sim.py` stops and names the variable when the driver gets one that is not put back there.

**The task.** It is a thread that takes strict turns with the host, so a sequence always runs the same way. Given a job
it runs at once, up to its first pause; a scan has four pauses, a step of the rest one, a power-up ahead of a refresh
one. The harness moves it on by one pause after each of its own calls, and a host that waits for a semaphore lets it run
until it gives it. So the host overtakes a refresh, the rest after it and a power-up, as on the device.

## What decides the glass

1. squid keeps a record of what the panel shows, 4 bits a pixel, and drives each pixel from there to the new image
   (E: `glass_state_buffer`). No host buffer is a baseline, so a stale one cannot ghost here. The model keeps a panel of
   its own and compares the record with it at every pass: a wrong record is C2.
2. FAST (DU) and PARTIAL (GC16) drive what differs. FULL drives every pixel in one pass, CLEAR in two: first all to one
   level, then the image (S: `run_refresh()`). `costs.txt` shows them as `d`, `c` and `cc`.
3. DU reaches black and white only and refuses an image that asks for more (E:). The stand-in refuses it too.
4. After a scan that broke off the record is not trusted: the next refresh is a CLEAR through white (S: `needs_clear`).
   The model leaves the upper half of such a pass mid-gray, and takes a FULL from a wrong record for a fault.
5. An image is 4 bits a pixel, the left one in the low nibble, 0 black, 15 white (`squid_display.h`). Levels between are
   "on a tone" to the harness, and which side of the middle they are on gives the glass bit.

## What the board's own checks hold it to

Kind "chip-driven panel" (`Sim.h`, `checkChip()`):

- the image is not written while a refresh still reads it (`awaitRefresh()`, D:);
- nothing is scanned with the supplies off;
- `panelNeedsChip()` says yes as long as the task works or the panel has its voltages: the app's light sleep asks it;
- `powerOffBetweenFrames()` neither waits for the panel's rest nor ends it, and a supply that refuses is not asked again
  by every call of an idle loop;
- a refresh that asked for the power-down has it in the end, also after a rest;
- `deepSleep()` leaves the panel off and the task idle;
- the edges squid drives beside erased text are those of the background shown (Dark Mode or not);
- `displayCommitted()` says no for a page that was lost, and only then.

## Assumptions

- **A-SQ-1** Between two calls of the host a refresh advances by a fixed share, not by time. An order of events that
  needs another ratio is not seen. The walks vary the calls, not the ratio.
- **A-SQ-2** A pass that is not broken off reaches its levels. Residue, edges and gray levels are for the camera.
- **A-SQ-3** A scan that breaks off leaves the pixels it drove on the way in the upper half and the rest untouched.
  Where it really stops does not matter to squid, which takes the whole panel for unknown.

## Acceptance

2027-01-01, dual buffer, 25 walks, each fault put into a scratch copy of the driver or of `display.c` (`run_sim.py
--sdk`). With none of them all hand cases and walks pass.

| Fault | Found by |
|---|---|
| a failed refresh is not tried again | `scan-fails`, C1; 7 walks |
| `displayCommitted()` always says yes | `scan-fails-twice`; 3 walks |
| `powerOffBetweenFrames()` does not look whether the panel rests | `rest-power-off`; 11 walks |
| `panelNeedsChip()` forgets the powered panel | every case |
| the mark "panel off" outlives the next refresh | 14 walks |
| no pause between two power-offs the supply refuses | `power-off-refused`; 7 walks |
| `deepSleep()` leaves the panel powered | `sleep-wake` |
| the power-down asked for with a page is lost after a rest | `rest-power-down` |
| the edges of the other background | `dark`; 4 walks |
| squid's record overwritten at a resync | `resync`, C2; 13 walks |
| no CLEAR after a failure (`display.c`) | `scan-fails`; 7 walks |
| a power-up ahead is not waited for | `power-on-ahead`; 4 walks |
| neither the facade nor the driver waits for the refresh before drawing | 8 cases; 17 walks |
| a gray page or a FAST page runs as another refresh | `costs.txt`, 13 and 47 cases |

Not found: the driver's own wait taken out alone. The facade waits before it calls the driver, so nothing is written
too early until both are gone.

## Not covered

The drawing engine, the waveform tables, the scan and its timing, the TPS65185 and the PCA9535: squid's own tests cover
the first two (`libs/display/squid/test`), the rest only a device. Temperature (the stand-in reads 25 C). The first
start of a device, when VCOM is measured and saved; a later reading is (`vcom-reading`). Memory that runs out at the
start.
