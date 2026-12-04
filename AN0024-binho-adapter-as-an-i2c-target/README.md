# AN0024: Using a Binho Supernova or Pulsar as an I2C target

Revision 1.0. Measured on firmware 4.7.2 with a Pulsar and a Supernova
linked by a Qwiic cable, both roles, 22/22 runs.

One adapter answers on the I2C bus as a memory at `0x50`; a second adapter reads and writes it.
The host fills the target's memory over USB and reads back what the controller wrote.

## Contents

| File | Description |
|---|---|
| `AN0024.md` | The application note, in Markdown |
| `AN0024.pdf` | The note as a PDF |
| `AN0024.<lang>.md`, `AN0024.<lang>.pdf` | Translations: `zh-Hans`, `zh-Hant`, `ja`, `ko` |
| `AN0024-assets.zip` | The note, `assets/i2c_target.py` and `assets/LICENSE` |
| `assets/i2c_target.py` | Arms one adapter as an I2C target and drives it from a second adapter |
| `assets/LICENSE` | MIT license covering the example code |

## Quick start

```
pip install --upgrade pycosmicsdk
python assets/i2c_target.py --controller <serial> --target <serial>
```
