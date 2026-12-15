# AN0025: Analyzing the consequences of legacy I2C clock stretching on an I3C bus

Revision 1.0. Measured on firmware 4.7.3 (section 5.5 also on 4.7.2) with two Supernovas and a
PIC18F16Q20 on one I3C bus.

A legacy I2C target that stretches the clock is not allowed on an I3C bus. This note runs that
non-compliant configuration on a bench to show what happens: I3C traffic with the target on the
bus, legacy reads with and without the Supernova's stretch-tolerant mode, the contention current
on SCL, and a target without its 50 ns spike filter.

## Contents

| File | Description |
|---|---|
| `AN0025.md` | The application note, in Markdown |
| `AN0025.pdf` | The note as a PDF |
| `AN0025.<lang>.md`, `AN0025.<lang>.pdf` | Translations: `zh-Hans`, `zh-Hant`, `ja`, `ko` |
| `AN0025-assets.zip` | The scripts and firmware below, and `LICENSE` |
| `assets/stretch_on_i3c_bus.py` | Runs each scenario of section 5 |
| `assets/i3c_target_emu.py` | Sets up the second Supernova as the I3C target |
| `assets/one_legacy_read.py` | One legacy read of the stretching target, for the scope and current captures |
| `assets/stretch_target_pic18q20.c` | PIC18F16Q20 firmware: I2C target that stretches SCL after its address |
| `assets/nofilter_target_pic18q20.c` | PIC18F16Q20 firmware for section 5.3: I3C module as legacy I2C target, spike filter on or off |
| `assets/blast_nofilter.py` | Section 5.3 host script: SDR writes and the PIC's event counters |
| `assets/LICENSE` | MIT license covering the example code |
