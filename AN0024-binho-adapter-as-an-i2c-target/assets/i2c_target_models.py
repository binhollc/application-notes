"""i2c_target_models.py: the EEPROM and REGISTER_MAP models of a Binho adapter in I2C target mode,
driven by a second adapter as the controller. Same wiring as i2c_target.py (a Qwiic cable).
    python i2c_target_models.py --controller <serial> --target <serial> [--rounds 20]
Each check prints one line; exit 0 when every round of every check passed.
"""
import argparse
import sys
import time

from pycosmicsdk import (
    Device,
    I2cPullUp,
    I2cTargetAddressMode,
    I2cTargetEepromBusyBehavior,
    I2cTargetMemoryLayout,
    I2cTargetModel,
    I2cTargetRegisterAccess,
    StatusCode,
)
from pycosmicsdk.errors import CosmicError, FirmwareError

ADDR = 0x50
WRITE_CYCLE_US = 5000


def bus(ctl_dev):
    i2c = ctl_dev.i2c()
    try:
        i2c.set_voltage(3300)
    except FirmwareError as e:
        if getattr(e, "status_code", None) != StatusCode.FW_EXTERNAL_VOLTAGE_DETECTED:
            raise
        i2c.use_external_voltage()
    i2c.bring_up(400_000, I2cPullUp.KOHM_2_2)
    return i2c


def acked(i2c):
    try:
        i2c.read(ADDR, 1, subaddress=bytes([0x00]))
        return True
    except CosmicError:
        return False


def eeprom(ctl_dev, tgt, busy):
    """Page wrap, busy time after a write, and a write-protect window."""
    tgt.bring_up(address=ADDR, address_mode=I2cTargetAddressMode.BIT_7,
                 address_width=I2cTargetMemoryLayout.BIT_8, model=I2cTargetModel.EEPROM)
    tgt.configure_eeprom(total_size=256, page_size=16, write_cycle_us=WRITE_CYCLE_US,
                         erase_cycle_us=0, busy_behavior=busy, erased_value=0xFF,
                         write_protect=(0xF0, 0x100))
    tgt.write_memory(0x00, b"\xff" * 256)
    i2c = bus(ctl_dev)
    res = {}
    # 1. An 8-byte write at 0x0C crosses the 16-byte page boundary: bytes 5-8 wrap to 0x00.
    data = bytes(range(0xA0, 0xA8))
    i2c.write(ADDR, data, subaddress=bytes([0x0C]))
    t0 = time.perf_counter()
    if busy == I2cTargetEepromBusyBehavior.NACK:
        # 2a. Ack polling: the address is NACKed until the write cycle ends.
        polls = 0
        while not acked(i2c):
            polls += 1
        res["busy_ms"] = (time.perf_counter() - t0) * 1e3
        res["nacked_polls"] = polls
    else:
        # 2b. Clock stretch: the first read after the write is held until the cycle ends.
        i2c.read(ADDR, 1, subaddress=bytes([0x00]))
        res["busy_ms"] = (time.perf_counter() - t0) * 1e3
    page = i2c.read(ADDR, 16, subaddress=bytes([0x00]))
    res["wrap_ok"] = page[0x0C:0x10] == data[:4] and page[0x00:0x04] == data[4:] and \
        page[0x04:0x0C] == b"\xff" * 8
    # 3. A write into the protected window is acknowledged and discarded.
    time.sleep(WRITE_CYCLE_US / 1e6 * 2)
    i2c.write(ADDR, b"\x11\x22", subaddress=bytes([0xF4]))
    time.sleep(WRITE_CYCLE_US / 1e6 * 2)
    res["wp_ok"] = i2c.read(ADDR, 2, subaddress=bytes([0xF4])) == b"\xff\xff"
    return res


def register_map(ctl_dev, tgt):
    """Read-only, read-write, write-only and a pinned (non-incrementing) region."""
    tgt.bring_up(address=ADDR, address_mode=I2cTargetAddressMode.BIT_7,
                 address_width=I2cTargetMemoryLayout.BIT_8, model=I2cTargetModel.REGISTER_MAP)
    R = I2cTargetRegisterAccess
    tgt.add_register_region(start=0x00, end=0x10, access=R.RO, width=1)
    tgt.add_register_region(start=0x10, end=0x20, access=R.RW, width=1)
    tgt.add_register_region(start=0x20, end=0x24, access=R.WO, width=1)
    tgt.add_register_region(start=0x30, end=0x32, access=R.RO, width=2, auto_increment=False)
    tgt.write_memory(0x00, bytes(range(0x40, 0x50)))      # RO defaults (e.g. ID registers)
    tgt.write_memory(0x10, b"\x00" * 16)
    tgt.write_memory(0x20, b"\x5a" * 4)
    tgt.write_memory(0x30, b"\x12\x34")
    i2c = bus(ctl_dev)
    res = {}
    i2c.write(ADDR, b"\xee\xee", subaddress=bytes([0x02]))               # RO: ACKed, discarded
    res["ro_ok"] = i2c.read(ADDR, 4, subaddress=bytes([0x00])) == bytes(range(0x40, 0x44))
    i2c.write(ADDR, b"\xc0\xff\xee", subaddress=bytes([0x10]))           # RW
    res["rw_ok"] = i2c.read(ADDR, 3, subaddress=bytes([0x10])) == b"\xc0\xff\xee"
    i2c.write(ADDR, b"\x01\x02", subaddress=bytes([0x20]))               # WO: stored, reads erased
    res["wo_ok"] = tgt.read_memory(0x20, 2) == b"\x01\x02" and \
        i2c.read(ADDR, 2, subaddress=bytes([0x20])) != b"\x01\x02"
    res["wo_reads"] = i2c.read(ADDR, 2, subaddress=bytes([0x20])).hex()
    res["pinned"] = i2c.read(ADDR, 6, subaddress=bytes([0x30])).hex()   # 16-bit, no increment
    res["pinned_ok"] = res["pinned"] == "123412341234"
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controller", required=True, help="full serial number")
    ap.add_argument("--target", required=True)
    ap.add_argument("--rounds", type=int, default=20)
    args = ap.parse_args()
    ctl_dev, tgt_dev = Device.open(serial=args.controller), Device.open(serial=args.target)
    for d, role in ((ctl_dev, "controller"), (tgt_dev, "target")):
        i = d.fetch_device_info()
        print(f"{role:10} {i.product_name} {i.serial_number[:8]} {i.fw_version}")
    tgt = tgt_dev.i2c_target()
    tally, last = {}, {}
    try:
        for n in range(args.rounds):
            for name, fn in (("eeprom-nack", lambda: eeprom(ctl_dev, tgt, I2cTargetEepromBusyBehavior.NACK)),
                             ("eeprom-stretch", lambda: eeprom(ctl_dev, tgt, I2cTargetEepromBusyBehavior.CLOCK_STRETCH)),
                             ("register-map", lambda: register_map(ctl_dev, tgt))):
                try:
                    r = fn()
                except CosmicError as exc:
                    r = {"error": f"{type(exc).__name__}: {exc}"[:120]}
                finally:
                    tgt.release(); ctl_dev.i2c_target().release()
                last[name] = r
                for k, v in r.items():
                    if k.endswith("_ok") or k == "error":
                        tally.setdefault(f"{name} {k}", 0)
                        tally[f"{name} {k}"] += bool(v) if k != "error" else 1
                if "busy_ms" in r:
                    tally.setdefault(f"{name} busy_ms", []).append(r["busy_ms"])
    finally:
        ctl_dev.close(); tgt_dev.close()
    ok = True
    for k, v in tally.items():
        if k.endswith("busy_ms"):
            print(f"{k}: min {min(v):.2f} median {sorted(v)[len(v)//2]:.2f} max {max(v):.2f} ms (write cycle {WRITE_CYCLE_US/1000} ms)")
        elif k.endswith("error"):
            print(f"{k}: {v}/{args.rounds}"); ok = False
        else:
            print(f"{k}: {v}/{args.rounds}"); ok &= v == args.rounds
    print("last:", last)
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
