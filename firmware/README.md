# Firmware

`vendor/` is a copy of the robot's control logic from the course repository
(TSEA29, LiU's GitLab, private), so the simulator can run the real code. Use
of the code is approved (`docs/decisions.md` 2026-11-21).

| | |
|---|---|
| Source commit | `e9daedf` (2026-12-10) |
| Uncommitted changes | yes, comments only: copied from a working copy whose comments were shortened after `e9daedf`. With comments stripped, every file is identical to `e9daedf` (checked 2026-12-12) |
| Copied | 2026-12-12 |

## What is in it

| Folder | From | What |
|---|---|---|
| `vendor/styrmodul/` | `styrmodul/logic` | State machine, PID, drive, gripper, route |
| `vendor/sensormodul/` | `sensormodul/logic` | Linearisation of the IR sensors, filter, debounce, gyro angle, tape |
| `vendor/protocol/` | `protocol/protocol.c`, `.h` | The messages between the boards |

Only the `.c` and `.h` files: not the hardware code, the course Makefiles or
the course's tests. The code builds on a Mac with plain `cc -std=c99` and no
warnings.

## Never edit `vendor/` by hand

Change the code in the course repository, then copy it again:

```
firmware/update.sh /path/to/TSEA29projekt/code
```

The script replaces `vendor/` and prints the source commit and whether the
copied files had uncommitted changes. Write both in the table above, in the
same pull request.

It also wraps every `#define` with a value in `styrmodul` and `sensormodul`
in `#ifndef`, so a build can change a setting without touching the code,
e.g. `-DSM_APPROACH_CM=55u`. The default stays the firmware's own.
`protocol` is left as it is: the message format is not something to tune.

## The library

`sim_api.c` does what the boards' main loops do around the logic
(Sensormodul's 20 ms tick, the Pi's forwarding and Start, Styrmodul's 25 ms
step), with plain integers in and out. `make -C firmware` builds it and the
logic into `build/libmazefw.dylib` (`.so` on Linux); `mazesim/firmware.py`
runs `make` itself the first time it is needed, so a changed C file is
rebuilt automatically. `make DEFS=-DSM_APPROACH_CM=55u` builds with another
setting.
