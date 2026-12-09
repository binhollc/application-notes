"""i2c_target.py: one Binho adapter emulates an I2C memory, a second one reads and writes it.

Wiring: SDA-SDA, SCL-SCL, GND-GND (a Qwiic cable does all three). The controller adapter
supplies the 3.3 V rail and the 2.2 kOhm pull-ups; the target adapter's own controller is
never initialized, so there is exactly one controller on the bus.

    pip install --upgrade pycosmicsdk
    python i2c_target.py --controller <serial> --target <serial> [--address 0x50]

Exit 0 when both directions round-trip, 1 otherwise.
"""
import argparse
import sys

from pycosmicsdk import (
    Device,
    I2cPullUp,
    I2cTargetAddressMode,
    I2cTargetMemoryLayout,
    I2cTargetModel,
    StatusCode,
)
from pycosmicsdk.errors import FirmwareError

PRELOAD = b"Hello from target"  # what the target serves at 0x00
WRITE_AT, WRITE_DATA = 0x40, bytes([0xDE, 0xAD, 0xBE, 0xEF])


def show(dev, role):
    info = dev.fetch_device_info()
    print(f"{role:10} {info.product_name} {info.serial_number[:8]} {info.fw_version}")


def expect_event(target, kind, address, length):
    """The target reports each transfer as an event: metadata only, the bytes stay in memory."""
    ev = target.wait_for_event(timeout=1.0)
    print(f"target event:    {ev.kind.name} at 0x{ev.memory_address:02X}, {ev.payload_length} bytes")
    return (ev.kind.name, ev.memory_address, ev.payload_length) == (kind, address, length)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controller", required=True, help="serial number (a prefix is not enough)")
    ap.add_argument("--target", required=True)
    ap.add_argument("--address", type=lambda s: int(s, 0), default=0x50)
    args = ap.parse_args()

    ctl_dev = Device.open(serial=args.controller)
    tgt_dev = Device.open(serial=args.target)
    show(ctl_dev, "controller")
    show(tgt_dev, "target")
    target = tgt_dev.i2c_target()
    ok = True
    try:
        # 1. Arm the target: a plain memory, one sub-address byte, preloaded from the host.
        target.bring_up(
            address=args.address,
            address_mode=I2cTargetAddressMode.BIT_7,
            address_width=I2cTargetMemoryLayout.BIT_8,
            model=I2cTargetModel.MEMORY,
        )
        target.write_memory(0x00, PRELOAD)
        print(f"target armed at 0x{args.address:02X}, preloaded {PRELOAD!r} at 0x00")

        # 2. The controller is the only rail and pull-up owner on the bus.
        i2c = ctl_dev.i2c()
        try:
            i2c.set_voltage(3300)
        except FirmwareError as e:
            # Something else already powers the bus (the other adapter's rail, or the board).
            if getattr(e, "status_code", None) != StatusCode.FW_EXTERNAL_VOLTAGE_DETECTED:
                raise
            i2c.use_external_voltage()
        i2c.bring_up(100_000, I2cPullUp.KOHM_2_2)
        print(f"bus {i2c.get_bus_voltage()} mV, scan: {[hex(a) for a in i2c.scan().addresses_7bit]}")

        # 3. Controller reads what the target host preloaded.
        got = i2c.read(args.address, len(PRELOAD), subaddress=bytes([0x00]))
        print(f"controller read  0x00: {got!r}")
        ok &= got == PRELOAD
        ok &= expect_event(target, "READ_TRANSFER", 0x00, len(PRELOAD))

        # 4. Controller writes; the target host reads it out of the emulated memory.
        i2c.write(args.address, WRITE_DATA, subaddress=bytes([WRITE_AT]))
        seen = target.read_memory(WRITE_AT, len(WRITE_DATA))
        print(f"controller wrote 0x{WRITE_AT:02X}: {WRITE_DATA.hex(' ')}, target holds {seen.hex(' ')}")
        ok &= seen == WRITE_DATA
        ok &= expect_event(target, "WRITE_TRANSFER", WRITE_AT, len(WRITE_DATA))
    finally:
        # Hand both roles back, or the next run (roles swapped) gets FW_I2C_ROLE_CONFLICT.
        # release() sends I2C_DEINIT, which tears down whichever role the bus holds,
        # so it also releases the controller.
        target.release()
        ctl_dev.i2c_target().release()
        ctl_dev.close()
        tgt_dev.close()

    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
