# AN0036: Testing MIPI I3C target error TE5, an illegally formatted CCC, with a Binho Supernova

Revision 1.0. Measured on a pre-release build of firmware 4.8.0 with one Supernova and an NXP P3T1755
target.

Sends GETBCR with the write bit and DISEC with the read bit, next to correctly formatted controls, and
reports the target's NACK on the logic analyzer and its recovery after the STOP separately.

## Contents

| File | Description |
|---|---|
| `AN0036.md` | The application note, in Markdown |
| `assets/i3c_target_errors.py` | Injects one SDR target error per round and reports error handling and recovery |
| `assets/logs/` | Output of every run in section 5 |
| `assets/LICENSE` | MIT license covering the example code |

## Verified configuration

| Item | Value |
|---|---|
| Controller | Binho Supernova, firmware 4.8.0 pre-release build 2196e57f, I3C HV port |
| Target | NXP P3T1755 on an FRDM-MCXN947, BCR 03h |
| Bus | 3.3 V, 2.2 kOhm pull-up on SDA; push-pull 12.5 MHz, open drain 1 MHz |
| Host | Linux, Python 3.14, pyCosmicSDK 1.11.1 with the error-injection pre-release build f55b3cb7 |
| Result | both wrong-direction addresses NACKed (1 MHz captures); next transfer after the STOP answered 80/80 |
