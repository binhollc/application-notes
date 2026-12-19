# AN0033: Testing MIPI I3C target error TE2, a write data parity error, with a Binho Supernova

Revision 1.0. Measured on Supernova firmware 4.8.0 pre-release build 2196e57f with an NXP P3T1755 on
an FRDM-MCXN947.

Writes a P3T1755 register with an inverted T-bit on the first data byte and reads it back: the
target sets its GETSTATUS protocol-error bit, ignores the byte after the error, and keeps the byte
with invalid parity.

## Contents

| File | Description |
|---|---|
| `AN0033.md` | The application note, in Markdown |
| `assets/i3c_target_errors.py` | Injects the error and reports error handling and recovery separately |
| `assets/LICENSE` | MIT license covering the example code |
| `assets/logs/` | Output of every run in section 5 |

## Verified configuration

| Item | Value |
|---|---|
| Controller | Binho Supernova, firmware 4.8.0 pre-release build 2196e57f, I3C HV port |
| Target | NXP P3T1755 on an FRDM-MCXN947, 3.3 V, 2.2 kOhm pull-up on SDA |
| Host | Linux, Python 3.14, pyCosmicSDK 1.11.1 with the error-injection pre-release build f55b3cb7 |
| Result | GETSTATUS protocol-error bit set 40/40; THIGH holds 5500h 40/40 at 1 and 12.5 MHz; reference frame 55A0h 20/20 |
