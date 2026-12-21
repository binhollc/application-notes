# AN0020 verification images

Two small firmware images for the NUCLEO-H503RB. They exist so that a firmware update made
through the debug port can be confirmed, and so that a debugger has something to observe:
flash one, read its name back out of flash, stop it at a known function, then flash the
other and see the name change.

| File | Description |
|---|---|
| `an0020_image_a.bin` | Prebuilt Image A, slow LED blink |
| `an0020_image_b.bin` | Prebuilt Image B, fast LED blink |
| `main.c` | Source for both images |
| `link.ld` | Linker script, 128 KB flash at 0x08000000, 32 KB SRAM |
| `Makefile` | Builds both images |

Both are 880 bytes and are linked to run from `0x08000000`.

## What they do

Each image prints a banner at reset and then one heartbeat line per second, at
**115200 8N1** on the ST-LINK virtual COM port, and blinks the user LED. Image B is identical
except that it reports `IMAGE B` and blinks at 5 Hz rather than 1 Hz.

The serial port is not needed to follow the note. Everything it shows is read through the
debug port.

## What is there for a debugger

| Symbol | Address | Purpose |
|---|---|---|
| `heartbeat` | `0x08000098` | A function of its own, called once a second. A breakpoint here is hit at a known rate |
| `g_heartbeat` | `0x20000000` | The seconds since reset, a global in RAM. Readable whether the core is halted or running |
| `Reset_Handler` | `0x08000258` | Where the core is after a reset |
| Image name text | `0x08000319` | The string `  Running: IMAGE A` or `IMAGE B`, in flash |

The addresses are the same in both images. To list them after a build:

```
arm-none-eabi-nm build/an0020_image_a.elf
```

`heartbeat` is kept out of line and `g_heartbeat` is volatile so that neither is optimized
away: the function has an address to break on, and the counter lives in RAM at a fixed
address.

## Board connections used

| Signal | Pin | Note |
|---|---|---|
| USART3_TX | PA4 | Alternate function 13, routed to the ST-LINK VCP |
| User LED (LD2) | PA5 | Active high |

Neither pin is one of the SWD pins (`PA13`, `PA14`), so the images run unchanged with a debug
probe attached.

## Building

```
make          # both images into build/
make hex      # also emit Intel HEX
make clean
```

Requires the Arm GNU toolchain; built with 13.3.Rel1. There is no HAL, no CubeMX and no CMSIS
dependency: every register the program touches is defined in `main.c`.

## License

MIT, the same as the rest of the AN0020 example code. See `../LICENSE`.
