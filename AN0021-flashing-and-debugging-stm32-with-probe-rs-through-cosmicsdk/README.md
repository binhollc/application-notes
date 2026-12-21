# AN0021: Flashing and debugging an STM32H503 with probe-rs through CosmicSDK and the Binho Atira

Revision 1.0. Measured with an Atira (firmware 1.3.0) and a NUCLEO-H503RB on CosmicSDK 1.11.1 and
1.12.0. The debug backend interface this note uses is part of CosmicSDK from release 1.11.0.

CosmicSDK drives the debug port of a Binho Atira through a debug backend, and probe-rs can be
that backend. A script keeps calling the SDK; the SDK starts probe-rs on the probe and passes
each request to it. This note shows the one configuration call that selects probe-rs, and a
procedure that programs an STM32H503, confirms the new image is running, single-steps it and
stops it at a breakpoint.

AN0020 covers pyOCD with the same procedure.

## Contents

| File | Description |
|---|---|
| `AN0021.md` | The application note, in Markdown |
| `assets/atira_debug.py` | Reference utility, shared with AN0020 |
| `assets/firmware/` | Two verification images: source, makefile and prebuilt binaries |
| `assets/LICENSE` | MIT license covering the example code |

## Quick start

```
set ATIRA_SDK_LIB=C:\CosmicSDK\lib\debugprobe.dll
set ATIRA_DEBUG_BACKEND=probe-rs
set ATIRA_DEBUG_TOOL=C:\Users\me\.ocd\probe-rs\probe-rs.exe
set ATIRA_DEBUG_TARGET=STM32H503RB

python assets/atira_debug.py power on
python assets/atira_debug.py flash assets/firmware/an0021_image_a.bin --address 0x08000000
python assets/atira_debug.py break 0x08000098 --hits 3 --read 0x20000000
```

The last command stops the core in the image's `heartbeat` function, which is called once a
second, and prints the seconds counter at each stop.

## Two things to know before starting

**The chip name is probe-rs's own.** The part is `STM32H503RB` to probe-rs and
`stm32h503rbtx` to pyOCD. A name taken from the other tool fails at attach, with probe-rs's
own message that the chip was not found.

**probe-rs reads memory while the core runs.** A script can watch a variable without
stopping the target, which pyOCD cannot do through the SDK's GDB server path. Section 6.8 of the note shows it.

## Verified configuration

| Item | Value |
|---|---|
| Target | NUCLEO-H503RB (STM32H503RB), supplied from the probe at 3.3 V, or from its ST-LINK USB |
| Probe | Binho Atira rev B, firmware 1.3.0 |
| CosmicSDK | 1.11.1 (MinGW build) and 1.12.0 (download page) |
| Backend | probe-rs 0.32.0 |
| Host | Windows 11, Python 3.12; Ubuntu, Python 3.14 |
| Interface | SWD |

macOS, JTAG, and targets other than the STM32H503 were not tested.
