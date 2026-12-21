# AN0027: NVMe-MI over MCTP on the Binho Supernova I3C port

Revision 1.0. Measured on firmware 4.8.0 with two Supernovas.

A Supernova plays the NVMe-MI management controller or a stand-in SSD on its I3C port, over the
MCTP SMBus and I3C bindings, and sends the NVMe-MI 2.2 (same as 2.1) Appendix C examples byte for byte.

## Contents

| File | Description |
|---|---|
| `AN0027.md` | The application note, in Markdown |
| `assets/nvme_mi_appendix_c.py` | Sends and checks Appendix C Examples 1-13, either end |
| `assets/LICENSE` | MIT license covering the example code |

## Quick start

```
python assets/nvme_mi_appendix_c.py --serial ME_SERIAL --endpoint &
python assets/nvme_mi_appendix_c.py --serial MC_SERIAL
```

Add `--i3c` to both for Examples 10-13. Pull-ups on SCL and SDA are required (section 3.2).

## Verified configuration

| Item | Value |
|---|---|
| Adapters | Two Binho Supernovas, firmware 4.8.0, I3C HV to HV at 3.3 V |
| Pull-ups | Binho Pulsar I2C bus, 2.2 kOhm |
| Host | Linux (Ubuntu 26.04), pyCosmicSDK 1.12.0 |
| Result | 20/20 SMBus (Examples 1-9), 20/20 I3C (Examples 10-13) |
