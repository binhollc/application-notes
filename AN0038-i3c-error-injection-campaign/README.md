# AN0038: Automated I3C target robustness testing with the Binho Supernova

Revision 1.0. Measured on Supernova firmware 4.8.0 with an NXP P3T1755 on an FRDM-MCXN947.

Runs every error-injection recipe of firmware 4.8.0 (T-bit, SCL stall, SCL glitch, SDA low under
read data, TE0-TE6, patterns, early-ended reads) over selected byte positions, bit positions and timing parameters, and reports per case the target's
recovery, identity (BCR + PID), what it stored, and any other register a corrupted write reached.

## Contents

| File | Description |
|---|---|
| `AN0038.md` | The application note, in Markdown |
| `assets/i3c_error_campaign.py` | The campaign: one injected frame per case, recovery check, register read-back |
| `assets/i3c_target_errors.py` | Bus bring-up, from AN0031; imported by the campaign |
| `assets/logs/` | Output of the campaign and GETSTATUS runs in section 6 |
| `assets/captures/` | Oscilloscope data of figures 3-4; Saleae Logic data and Binho I3C Analyzer tables of figures 2 and 5 and the glitch frame, CSV |
| `figures/` | Figures referenced from the note |
| `assets/LICENSE` | MIT license covering the example code |

## Verified configuration

| Item | Value |
|---|---|
| Controller | Binho Supernova rev C, firmware 4.8.0, I3C HV port |
| Target | NXP P3T1755 on an FRDM-MCXN947, BCR 03h |
| Bus | 3.3 V, 2.2 kOhm pull-up on SDA; push-pull 12.5 MHz, open drain 1 MHz |
| Host | Linux, Python 3.14.4, pyCosmicSDK 1.12.0 |
| Result | 109 cases x 2 rates x 20 rounds = 4,360 executions, 66 s: final check (BCR + PID) 218/218 rows; unintended value in 12 of 24 SCL-glitch positions, write redirected to register 01h in 6 more |
| GETSTATUS | Protocol Error set after parity errors; not set after the glitch that stored 1190h (20/20 at both rates) |
| Captures | Saleae Logic 24 MS/s + Binho I3C Analyzer 4.2.1 (figures 2, 5); Acute MSO3124V 250 MS/s (figures 3, 4) |
