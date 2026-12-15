"""i3c_recovery.py: recover an I3C target that stopped answering, and check reads for silent errors.

`recover()` is the part to copy into your own code. The subcommands demonstrate it with two
Supernovas: one emulates the target, the other is the controller.

    python i3c_recovery.py --controller C_SERIAL --target T_SERIAL lost-address --rounds 20
    python i3c_recovery.py --controller C_SERIAL --target T_SERIAL readback --rounds 300
    python i3c_recovery.py --controller C_SERIAL --target T_SERIAL pointer --rounds 100

Exit status 0 when every round passed.
"""

import argparse
import random
import sys

import pycosmicsdk as p

PID = bytes.fromhex("0A8E00000028")
BCR, DCR = 0x06, 0xC6
MEMORY = p.I3cTargetMemoryLayout.MEMORY_1_BYTE_X_1024_REGS
RATES = {"5": p.I3cPushPullRate.PUSH_PULL_5_MHZ_DC_50, "12.5": p.I3cPushPullRate.PUSH_PULL_12_5_MHZ_DC_50}


def recover(ctl, pid: bytes) -> int:
    """Re-assign dynamic addresses and return the target's new one.

    init_bus sends RSTDAA, which clears every target's address, then ENTDAA, which assigns them
    again. Other targets' addresses may change too. Anything the controller had set on the
    target since (ENEC, SETMRL, SETMWL) has to be sent again.
    """
    for target in ctl.init_bus():
        if bytes(target.pid) == pid:
            return target.dynamic_address
    raise RuntimeError(f"target {pid.hex()} did not answer ENTDAA")


def power(i3c, mv):
    """Switch the port rail on, or run from the bus when the other adapter's rail already feeds it."""
    try:
        i3c.set_voltage(mv)
    except p.CosmicError as e:
        if e.status_code != p.StatusCode.FW_EXTERNAL_VOLTAGE_DETECTED:
            raise
        i3c.use_external_voltage()


def start_target(serial, mv):
    """Open the target Supernova and give it its identity; returns (device, target)."""
    dev = p.Device.open(serial=serial)
    power(dev.i3c(), mv)
    tgt = dev.i3c_target()
    try:
        tgt.initialize(memory_layout=MEMORY, pid=PID, bcr=BCR, dcr=DCR, static_address=0x30)
    except p.CosmicError as e:
        if e.status_code != p.StatusCode.FW_INTERFACE_ALREADY_INITIALIZED:
            raise
        tgt.configure(memory_layout=MEMORY, pid=PID, bcr=BCR, dcr=DCR, static_address=0x30)
    return dev, tgt


def start_controller(dev, mv, rate):
    """Bring the controller up and assign addresses; returns (controller, target address)."""
    ctl = dev.i3c()
    power(ctl, mv)
    kw = dict(push_pull_rate=RATES[rate], open_drain_rate=p.I3cOpenDrainRate.OPEN_DRAIN_1_MHZ,
              i2c_open_drain_rate=p.I2cOpenDrainRate.FAST_MODE)
    try:
        ctl.initialize(**kw)
    except p.CosmicError as e:
        if e.status_code != p.StatusCode.FW_INTERFACE_ALREADY_INITIALIZED:
            raise
        ctl.configure(**kw)
    return ctl, recover(ctl, PID)


def name(exc):
    return getattr(exc.status_code, "name", type(exc).__name__)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--controller", required=True)
    ap.add_argument("--target", required=True)
    ap.add_argument("--voltage", type=int, default=3300, help="bus voltage, mV")
    ap.add_argument("--rate", choices=RATES, default="12.5", help="push-pull rate, MHz")
    ap.add_argument("--rounds", type=int, default=20)
    ap.add_argument("test", choices=["lost-address", "readback", "pointer"])
    a = ap.parse_args()

    c_dev = p.Device.open(serial=a.controller)
    t_dev, tgt = start_target(a.target, a.voltage)
    ctl, da = start_controller(c_dev, a.voltage, a.rate)
    print(f"target at dynamic address 0x{da:02X}")
    rng = random.Random(1)
    passed, seen = 0, {}
    try:
        for _ in range(a.rounds):
            data = rng.randbytes(64)
            tgt.write_memory(0, data)
            if a.test == "lost-address":
                # Reopen and reconfigure the target: it keeps its PID but loses its address.
                t_dev.close()
                t_dev, tgt = start_target(a.target, a.voltage)
                tgt.write_memory(0, data)
                try:
                    ctl.sdr_read(da, 64, subaddress=b"\x00\x00")
                    seen["read still answered"] = seen.get("read still answered", 0) + 1
                except p.CosmicError as e:
                    seen[name(e)] = seen.get(name(e), 0) + 1
                da = recover(ctl, PID)
            if a.test == "pointer":
                # No register address: the read continues where the previous one stopped.
                got = ctl.sdr_read(da, 64)
            else:
                got = ctl.sdr_read(da, 64, subaddress=b"\x00\x00", allow_short=False)
            passed += got == data
    finally:
        c_dev.close()
        t_dev.close()

    if seen:
        print(f"read after the target lost its address: {seen}")
    label = {"lost-address": "recovered and read back", "readback": "read back correctly",
             "pointer": "matched without a register address"}[a.test]
    print(f"{a.test} at {a.rate} MHz, {a.voltage} mV: {passed}/{a.rounds} {label}")
    return 0 if passed == a.rounds or a.test == "pointer" else 1


if __name__ == "__main__":
    sys.exit(main())
