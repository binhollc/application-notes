# AN0026: Stress-testing I3C controllers using the Binho Supernova as a programmable I3C target

Revision 1.1. Measured on firmware 4.7.2 with two Supernovas on one
I3C bus, at 5 and 12.5 MHz; longer runs on firmware 4.7.4.

Five tests where the target does something legal but unusual: IBI floods, Hot-Join storms, MRL/MWL
changed every round, reads ended early by the target, and transfers at the maximum lengths.

## Contents

| File | Description |
|---|---|
| `AN0026.md` | The application note, in Markdown |
| `AN0026.pdf` | The note as a PDF |
| `AN0026.<lang>.md`, `AN0026.<lang>.pdf` | Translations: `zh-Hans`, `zh-Hant`, `ja`, `ko` |
| `AN0026-assets.zip` | The note, `assets/i3c_controller_stress.py`, `assets/i3c_target_emu.py` and `assets/LICENSE` |
| `assets/i3c_controller_stress.py` | Runs the five stress tests |
| `assets/i3c_target_emu.py` | Target setup used by the stress script (AN0023) |
| `assets/LICENSE` | MIT license covering the example code |
| `figures/` | Figures used by the note |

## Quick start

```
pip install --upgrade pycosmicsdk
python assets/i3c_controller_stress.py --controller <serial> --target <serial> --rate 12.5 ibi-flood --rounds 1000
```
