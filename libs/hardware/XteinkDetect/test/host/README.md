# Display probe regression test

From the SDK root:

```sh
sh libs/hardware/XteinkDetect/test/host/run.sh
```

It builds the test twice. The X4 Pro is an ESP32-S3 profile and can't share a binary with the C3 X3/X4,
so its cases (the BOE 0x40/0x41/0x42 panel IDs) are a build of their own.

The test compiles the production detector and real board profiles against GPIO,
time, I2C, and NVS stubs. The simulated display rejects reads on the wrong clock
phase or with the wrong SDA mode and records command bytes, reset timestamps,
read lengths, and pin release. It covers stock X3 ID selection, absent FLG/MTP,
delayed/stuck BUSY, unknown IDs, direct X3 probing with the X4 boot profile,
controller promotion, and unchanged X4 VER/FLG/MTP transactions.

This verifies host protocol behavior, not the electrical behavior of a physical
display. Test affected hardware with the new `[XTDET] X3 stock probe` log,
including cold boots and sleep/wake.
