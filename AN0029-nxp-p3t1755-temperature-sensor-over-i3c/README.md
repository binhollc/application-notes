# AN0029: Interfacing the NXP P3T1755 temperature sensor over I3C with the Binho Supernova

Revision 1.0. Measured on firmware 4.7.3 with a Supernova and the P3T1755 on an FRDM-MCXN947.

Brings up the P3T1755 on an FRDM-MCXN947 as an I2C device, then as an I3C target via SETDASA, and
delivers its over- and under-temperature alert as an in-band interrupt with no alert pin wired.

## Contents

| File | Description |
|---|---|
| `AN0029.md` | The application note, in Markdown |
| `assets/p3t1755.py` | scan, legacy, info, read, alert and rates commands |
| `assets/LICENSE` | MIT license covering the example code |

## Verified configuration

| Item | Value |
|---|---|
| Controller | Binho Supernova HW-C, firmware 4.7.3 |
| Target | P3T1755 on an NXP FRDM-MCXN947, mikroBUS J5 RX/TX, 3.3 V |
| Host | Linux (Ubuntu 26.04), Python 3.14, pyCosmicSDK 1.11.1 |
| Result | alert 160/160 IBIs (4 runs × 20 rounds × 2); 100/100 reads at 3.125-12.5 MHz, 2 runs |
