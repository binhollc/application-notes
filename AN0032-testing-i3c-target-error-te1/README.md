# AN0032: Testing MIPI I3C target error TE1, a CCC code parity error, with a Binho Supernova

Revision 1.0. Measured on Supernova firmware 4.8.0 pre-release build 2196e57f with an NXP P3T1755
target.

Sends a direct GETBCR whose CCC code carries an inverted T-bit, compares it on a logic analyzer with
the same frame with a correct T-bit, and checks the target's error handling and its recovery with the
HDR Exit Pattern separately.

## Contents

| File | Description |
|---|---|
| `AN0032.md` | The application note, in Markdown |
| `assets/i3c_target_errors.py` | Injects one SDR target error per round and reports error handling and recovery separately |
| `assets/logs/` | Output of every run in section 5 |
| `assets/LICENSE` | MIT license covering the example code |

## Verified configuration

| Item | Value |
|---|---|
| Controller | Binho Supernova, firmware 4.8.0 pre-release build 2196e57f, I3C HV port |
| Target | NXP P3T1755 on an NXP FRDM-MCXN947, dynamic address 08h after ENTDAA |
| Bus | 3.3 V, 2.2 kOhm pull-up on SDA; push-pull 12.5 MHz, open drain 1 MHz |
| Host | Linux, Python 3.14, pyCosmicSDK 1.11.1 with the error-injection pre-release build f55b3cb7 |
| Result | target NACKs its address after the TE1 frame; final GETBCR after HDR Exit Pattern 20/20 at 1 and 12.5 MHz and 20/20 for the reference frame; GETSTATUS protocol-error bit clear |
