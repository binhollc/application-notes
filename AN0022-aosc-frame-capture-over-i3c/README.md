# AN0022: Capturing MIPI CSI-2 AOSC image frames over I3C with the Binho Supernova

Revision 1.0. Run against an AOSC target emulator on an FRDM-MCXN947, not AOSC silicon.

MIPI CSI-2 AOSC carries image frames from a sensor over I3C. This note shows a Binho Supernova,
driven from Python, acting as the AOSC host in Optimal Transport Mode: it requests a frame,
waits for the Frame Start IBI, reads the frame in SDR or HDR-DDR, strips the padding and checks
the CRC. Frames can be saved to disk or handed to your own code as they arrive.

The scripts omit CSI-2 details that are in the MIPI CSI-2 specification; fill in their `CSI-2
VALUES` block from the specification. MIPI Alliance member organizations may request the
complete AOSC reference implementation by contacting techsupport@binho.io and referencing
application note AN0022. Please include your organization name and the CSI-2 specification
revision applicable to your implementation.

## Contents

| File | Description |
|---|---|
| `AN0022.md` | The application note, in Markdown |
| `assets/aosc_otm_capture.py` | Capture script; fill in the `SETTINGS` block with your sensor's values |
| `assets/aosc_sim_check.py` | Runs the capture script against a simulated sensor, no hardware needed |
| `assets/LICENSE` | MIT license covering the example code |

## Quick start

```
pip install --upgrade pycosmicsdk
cd assets
python aosc_otm_capture.py --selftest     # CRC and parser, no hardware
python aosc_sim_check.py                  # full capture against a simulated sensor
# edit SETTINGS in aosc_otm_capture.py, then:
python aosc_otm_capture.py
```

## Two things to know before starting

**Every sensor-specific value is a setting.** Register addresses, frame geometry, transport and
bus voltage come from the sensor datasheet and go in the `SETTINGS` block. Check
`BUS_VOLTAGE_MV` against the sensor's I/O level before connecting.

**Host-to-adapter transaction overhead sets the pace.** Each read is a USB round trip, about
7 ms in SDR and 11 ms in HDR-DDR. The sensor's FIFO has to absorb the delay between its Frame
Start IBI and the first read. `T_RESP_US` is only printed, not enforced, and the printed
IBI->read time excludes USB transit. Section 8 of the note gives the numbers.

## Verified configuration

| Item | Value |
|---|---|
| Host | Linux, Python 3.14 |
| pycosmicsdk | 1.11.1 |
| Supernova | Firmware 4.7.3 |
| Sensor | AOSC target emulator on FRDM-MCXN947, and the simulated sensor in `aosc_sim_check.py` |
