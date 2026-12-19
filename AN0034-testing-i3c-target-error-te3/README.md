# AN0034: Testing MIPI I3C target error TE3 with a Binho Supernova

Revision 1.0. Measured on firmware 4.8.0 pre-release build 2196e57f with one Supernova and an NXP
P3T1755 target.

Sends an ENTDAA whose assigned address carries an inverted PAR bit, shows the target's NACK on a
logic analyzer, and checks that the next ENTDAA assigns the target normally.

## Contents

| File | Description |
|---|---|
| `AN0034.md` | The application note, in Markdown |
| `assets/i3c_target_errors.py` | Injects one target error type per run and reports error handling and recovery separately |
| `assets/logs/` | Output of every run in section 5 |
| `assets/LICENSE` | MIT license covering the example code |

## Verified configuration

| Item | Value |
|---|---|
| Adapter | Binho Supernova, firmware 4.8.0 pre-release build 2196e57f, I3C HV port |
| Target | NXP P3T1755 on an FRDM-MCXN947, 3.3 V, 2.2 kOhm pull-up on SDA |
| Host | Linux, Python 3.14, pyCosmicSDK 1.11.1 with the error-injection pre-release build f55b3cb7 |
| Result | first GETBCR to the bad-parity address NACKed 40/40; final GETBCR after ENTDAA 40/40 (20 each at 1 and 12.5 MHz) |
