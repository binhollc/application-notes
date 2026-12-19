# AN0037: Testing MIPI I3C target error TE6, a target transmit monitoring error, with a Binho Supernova

Revision 1.0. Measured on firmware 4.8.0 pre-release build 2196e57f with an NXP P3T1755 target on an
FRDM-MCXN947.

Pulls SDA low on one bit the target sends as 1 during a GETPID and reports error handling, GETSTATUS
and recovery separately. On the P3T1755 the contended bit settled at 1.12 V, between the input
thresholds, so the result is inconclusive; about 42 mA contention current was measured on a second bench.

## Contents

| File | Description |
|---|---|
| `AN0037.md` | The application note, in Markdown |
| `assets/i3c_target_errors.py` | Error-injection and recovery script for the TE0 to TE6 series |
| `assets/logs/` | Output of every run in section 5 |
| `assets/LICENSE` | MIT license covering the example code |

## Verified configuration

| Item | Value |
|---|---|
| Controller | Binho Supernova, firmware 4.8.0 pre-release build 2196e57f, I3C HV port |
| Target | NXP P3T1755 on an FRDM-MCXN947, 3.3 V bus, 2.2 kOhm pull-up on SDA |
| Host | Linux, Python 3.14, pyCosmicSDK 1.11.1 with the error-injection pre-release build f55b3cb7 |
| Result | next transfer after the STOP answered 20/20 at 1 MHz and 20/20 at 12.5 MHz; protocol-error bit clear 40/40 |
