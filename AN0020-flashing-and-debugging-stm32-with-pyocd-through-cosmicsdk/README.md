# AN0020: Flashing and debugging an STM32H503 with pyOCD through CosmicSDK and the Binho Atira

Revision 1.0. Measured with an Atira (firmware 1.3.0) and a NUCLEO-H503RB on CosmicSDK 1.11.1 and
1.12.0. The debug backend interface this note uses is part of CosmicSDK from release 1.11.0.

CosmicSDK drives the debug port of a Binho Atira through a debug backend, and pyOCD can be
that backend. A script keeps calling the SDK; the SDK starts pyOCD on the probe and passes
each request to it. This note shows the one configuration call that selects pyOCD, and a
procedure that programs an STM32H503, confirms the new image is running, single-steps it and
stops it at a breakpoint.

AN0021 covers probe-rs with the same procedure.

## Contents

| File | Description |
|---|---|
| `AN0020.md` | The application note, in Markdown |
| `assets/atira_debug.py` | Reference utility, shared with AN0021 |
| `assets/firmware/` | Two verification images: source, makefile and prebuilt binaries |
| `assets/LICENSE` | MIT license covering the example code |

## Quick start

```
set ATIRA_SDK_LIB=C:\CosmicSDK\lib\debugprobe.dll
set ATIRA_DEBUG_BACKEND=pyocd
set ATIRA_DEBUG_TOOL=C:\Users\me\.ocd\pyocd\Scripts\pyocd.exe
set ATIRA_DEBUG_TARGET=stm32h503rbtx

python assets/atira_debug.py power on
python assets/atira_debug.py flash assets/firmware/an0020_image_a.bin --address 0x08000000
python assets/atira_debug.py break 0x08000098 --hits 3 --read 0x20000000
```

The last command stops the core in the image's `heartbeat` function, which is called once a
second, and prints the seconds counter at each stop.

## Two things to know before starting

**Through the SDK, pyOCD does not answer while the core runs.** Memory can be read only on a halted core.
A read on a running core returns `DEBUGPROBE_DEBUG_NOT_HALTED` and sends nothing to the
target. A script that watches a variable has to halt, read and resume. Section 6.8 of the
note shows it.

**pyOCD needs the part's device pack.** Install it with `pyocd pack install stm32h503rb`
before the first attach, or the attach fails with pyOCD's own message that the target type is
not recognized.

## Verified configuration

| Item | Value |
|---|---|
| Target | NUCLEO-H503RB (STM32H503RB), supplied from the probe at 3.3 V, or from its ST-LINK USB |
| Probe | Binho Atira rev B, firmware 1.3.0 |
| CosmicSDK | 1.11.1 (MinGW build) and 1.12.0 (download page) |
| Backend | pyOCD 0.46.1, with Keil.STM32H5xx_DFP 2.3.1 |
| Host | Windows 11, Python 3.12; Ubuntu, Python 3.14 |
| Interface | SWD |

macOS, JTAG, and targets other than the STM32H503 were not tested.
