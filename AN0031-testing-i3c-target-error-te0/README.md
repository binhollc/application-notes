# AN0031: Testing MIPI I3C target error TE0, an invalid broadcast address, with a Binho Supernova

Revision 1.0. Measured on Supernova firmware 4.8.0 pre-release build 2196e57f with an NXP P3T1755 on an
FRDM-MCXN947.

Sends the TE0 headers 7Fh/W and 7Eh/R by error injection, decodes them on a Saleae Logic, and checks
the target's recovery with the HDR Exit Pattern. A host-paced test verifies recovery after TE0, not
the required wait for the HDR Exit Pattern.

## Contents

| File | Description |
|---|---|
| `AN0031.md` | The application note, in Markdown |
| `assets/i3c_target_errors.py` | Injects a target error and reports error handling and recovery separately |
| `assets/logs/` | Output of every run in section 5 |
| `assets/LICENSE` | MIT license covering the example code |

## Verified configuration

| Item | Value |
|---|---|
| Controller | Binho Supernova, firmware 4.8.0 pre-release build 2196e57f, I3C HV port |
| Target | NXP P3T1755 on an FRDM-MCXN947, BCR 03h |
| Bus | 3.3 V, 2.2 kOhm pull-up on SDA; push-pull 12.5 MHz, open drain 1 MHz |
| Host | Linux, Python 3.14, pyCosmicSDK 1.11.1 with the error-injection pre-release build f55b3cb7 |
| Result | No device acknowledged 7Fh/W or 7Eh/R (1 MHz captures); final GETBCR after the HDR Exit Pattern 80/80 at 1 and 12.5 MHz |
