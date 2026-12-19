# AN0035: Testing MIPI I3C target error TE4, a missing 7Eh/R during dynamic address assignment, with a Binho Supernova

Revision 1.0. Measured on Supernova firmware 4.8.0 pre-release build 2196e57f with an NXP P3T1755
target on an FRDM-MCXN947.

Sends an ENTDAA with 7Eh/W in place of 7Eh/R after the repeated START, shows the NACK on a logic
analyzer, and checks that a later ENTDAA assigns the target normally.

## Contents

| File | Description |
|---|---|
| `AN0035.md` | The application note, in Markdown |
| `assets/i3c_target_errors.py` | Injects the error and reports error handling and recovery separately |
| `assets/logs/` | Output of every run in section 5 |
| `assets/LICENSE` | MIT license covering the example code |

## Verified configuration

| Item | Value |
|---|---|
| Adapter | Binho Supernova, firmware 4.8.0 pre-release build 2196e57f, I3C HV port at 3.3 V |
| Target | NXP P3T1755 on an FRDM-MCXN947, 2.2 kOhm pull-up on SDA |
| Host | Linux, Python 3.14, pyCosmicSDK 1.11.1 with the error-injection pre-release build f55b3cb7 |
| Result | no device acknowledged 7Eh/W; final GETBCR after ENTDAA 20/20 at each of 1 and 12.5 MHz |
