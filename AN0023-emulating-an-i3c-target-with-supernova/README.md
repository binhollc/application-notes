# AN0023: Emulating an I3C target with a Binho Supernova

Revision 1.1. Measured on firmware 4.7.2 with two Supernovas on one
I3C bus, at 5 and 12.5 MHz; bus captures on firmware 4.7.4.

One Supernova in I3C target mode takes the identity (PID, BCR, DCR, static address) and 1 KB
memory the host sets, raises IBIs and Hot-Joins on demand, and reports every transfer. A second
Supernova acts as the controller under test.

## Contents

| File | Description |
|---|---|
| `AN0023.md` | The application note, in Markdown |
| `AN0023.pdf` | The note as a PDF |
| `AN0023.<lang>.md`, `AN0023.<lang>.pdf` | Translations: `zh-Hans`, `zh-Hant`, `ja`, `ko` |
| `AN0023-assets.zip` | The note, `assets/i3c_target_emu.py` and `assets/LICENSE` |
| `assets/i3c_target_emu.py` | Sets up the emulated target and checks a controller against it |
| `assets/LICENSE` | MIT license covering the example code |
| `figures/` | Figures used by the note |

## Quick start

```
pip install --upgrade pycosmicsdk
python assets/i3c_target_emu.py --controller <serial> --target <serial> bringup
```
