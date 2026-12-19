# AN0028: Recovering an I3C bus with a Binho Supernova

Revision 1.0. Measured on firmware 4.7.3 with two Supernovas; the HDR exit in section 5.1 on firmware
4.7.3 and 4.7.4 with a P3T1755 target.

Maps each "target stopped answering" error to its cause and recovery, from RSTDAA + ENTDAA to an
adapter reset, and separates a failed transfer from unexpected data caused by the register pointer.

## Contents

| File | Description |
|---|---|
| `AN0028.md` | The application note, in Markdown |
| `assets/i3c_recovery.py` | `recover()` plus three demonstrations with two Supernovas |
| `assets/LICENSE` | MIT license covering the example code |

## Verified configuration

| Item | Value |
|---|---|
| Adapters | Two Binho Supernovas, firmware 4.7.3, I3C HV to HV at 3.3 V |
| Pull-ups | Binho Pulsar I2C bus, 2.2 kOhm |
| Host | Linux (Ubuntu 26.04), pyCosmicSDK 1.11.1 |
| Result | lost-address 20/20 recovered at 5 and 12.5 MHz; readback 300/300 at each rate |
