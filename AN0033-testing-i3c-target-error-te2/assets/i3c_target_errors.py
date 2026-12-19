"""i3c_target_errors.py: inject a MIPI I3C SDR target error (TE0-TE6) and check how the target handles it.

A Binho Supernova (firmware with error injection) is the controller. Each round sends one frame
carrying the error and reports three things separately:

  1. the first GETBCR after the frame, and the target's GETSTATUS protocol-error bit (read once
     before the frame too, so a set bit belongs to this round)
  2. error handling the host can see: for TE2, what the register holds after the write with invalid parity;
     for the other types this needs an oscilloscope on SDA and SCL
  3. the recovery the I3C Basic specification gives for the error type, then a final GETBCR

    python i3c_target_errors.py --controller SERIAL --te 1 --rounds 20
    python i3c_target_errors.py --controller SERIAL --te 0 --variant 7e-r --frame-rate 12.5

Exit status 0 when the final GETBCR answered in every round. The TE2 read-back is reported, not
graded: the specification does not say whether a target may keep a byte with a parity error.
"""

import argparse
import sys
import time

import pycosmicsdk as p
from pycosmicsdk import I3cErrorInjectionOp as Op

GETBCR, GETPID, DISEC = 0x8E, 0x8D, 0x81
FRAME_RATES = {"1": p.I3cErrorInjectionRate.RATE_1MHZ, "12.5": p.I3cErrorInjectionRate.RATE_12_5MHZ}

# The recovery I3C Basic v1.1.1 Table 59 gives for each error type.
RECOVERY = {
    0: "HDR Exit Pattern",
    1: "HDR Exit Pattern",
    2: "the frame's STOP",
    3: "the frame's STOP, then ENTDAA",
    4: "the frame's STOP, then ENTDAA",
    5: "the frame's STOP",
    6: "the frame's STOP",
}
VARIANTS = {0: ["7f-w", "7e-r"], 5: ["getbcr-w", "disec-r"]}


def error_frame(te, variant, address, pid, write_check):
    """The error_injection_run arguments for one frame carrying the error."""
    if te == 0:  # broadcast address with a one-bit error (7Fh/W), or 7Eh with a read
        return dict(op=Op.BAD_HEADER, address=0x7F if variant == "7f-w" else 0x7E,
                    data=[0 if variant == "7f-w" else 1])
    if te == 1:  # direct GETBCR, T-bit after the CCC code inverted
        return dict(op=Op.GETBCR, address=address, tbit_byte=0)
    if te == 2:  # register write, T-bit of the first data byte (after the register number) inverted
        reg, _, bad = write_check
        return dict(op=Op.PRIVATE_WRITE, address=address, data=[reg, *bad], tbit_byte=1)
    if te == 3:  # RSTDAA, ENTDAA, assigned address sent with its PAR bit inverted
        return dict(op=Op.ENTDAA_BAD_PARITY, address=address)
    if te == 4:  # RSTDAA, ENTDAA, 7Eh/W instead of 7Eh/R after the repeated START
        return dict(op=Op.ENTDAA_BAD_HEADER, data=[0xFC])
    if te == 5:  # GETBCR (read only) addressed with W, or DISEC (write only) addressed with R
        return dict(op=Op.DIRECT_CCC_RNW, address=address,
                    ccc=GETBCR if variant == "getbcr-w" else DISEC,
                    data=[0 if variant == "getbcr-w" else 1])
    # TE6: during GETPID the controller drives SDA low on a bit the target sends as 1
    # (the PID comes from ENTDAA: a GETPID here would be the first frame a scope triggers on)
    byte, bit = next((i, b) for i, v in enumerate(pid) for b in range(8) if v & (0x80 >> b))
    return dict(op=Op.READ_SDA_LOW, address=address, ccc=GETPID, read_length=6,
                inject_byte=byte, inject_bit=bit)


def power(i3c, mv):
    """Switch the port rail on, or run from the bus when another supply already feeds it."""
    try:
        i3c.set_voltage(mv)
    except p.CosmicError as e:
        if e.status_code != p.StatusCode.FW_EXTERNAL_VOLTAGE_DETECTED:
            raise
        i3c.use_external_voltage()


def start(dev, mv):
    """Bring the controller up at 12.5 MHz push-pull and assign dynamic addresses."""
    i3c = dev.i3c()
    power(i3c, mv)
    kw = dict(push_pull_rate=p.I3cPushPullRate.PUSH_PULL_12_5_MHZ_DC_50,
              open_drain_rate=p.I3cOpenDrainRate.OPEN_DRAIN_1_MHZ,
              i2c_open_drain_rate=p.I2cOpenDrainRate.FAST_MODE)
    try:
        i3c.initialize(**kw)
    except p.CosmicError as e:
        if e.status_code != p.StatusCode.FW_INTERFACE_ALREADY_INITIALIZED:
            raise
        i3c.configure(**kw)
    i3c.hdr_exit_pattern()  # a target may still be ignoring the bus after an earlier run
    return i3c, i3c.init_bus()


def address_of(targets, pid):
    """The dynamic address of the target with this PID, or None."""
    return next((t.dynamic_address for t in targets if bytes(t.pid) == pid), None)


def attempt(fn, *args, **kw):
    """fn's result, or the name of the error it raised."""
    try:
        return fn(*args, **kw)
    except p.CosmicError as e:
        return getattr(e.status_code, "name", type(e).__name__)


def count(d, key):
    d[key] = d.get(key, 0) + 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--controller", required=True, help="Supernova serial number")
    ap.add_argument("--te", type=int, choices=range(7), required=True, help="error type, 0-6")
    ap.add_argument("--variant", help="TE0: 7f-w or 7e-r; TE5: getbcr-w or disec-r")
    ap.add_argument("--pid", help="the target's 48-bit PID in hex; default: the target at --address")
    ap.add_argument("--address", type=lambda v: int(v, 0), default=0x08,
                    help="the target's dynamic address after ENTDAA, when --pid is not given")
    ap.add_argument("--write-check", default="03:6000:55A0",
                    help="TE2: REGISTER:GOOD:BAD in hex. GOOD is written normally, BAD with a parity "
                         "error, then the register is read back. Default: P3T1755 THIGH")
    ap.add_argument("--frame-rate", choices=FRAME_RATES, default="1", help="SCL rate of the error frame, MHz")
    ap.add_argument("--voltage", type=int, default=3300, help="bus voltage, mV")
    ap.add_argument("--rounds", type=int, default=20)
    ap.add_argument("--reference", action="store_true",
                    help="TE1, TE2: send the same frame with a correct T-bit, for comparison")
    ap.add_argument("--pause", type=float, default=0, help="seconds to wait before the first error frame, to arm a scope")
    a = ap.parse_args()
    variant = a.variant or VARIANTS.get(a.te, [None])[0]
    reg, good, bad = a.write_check.split(":")
    write_check = (int(reg, 16), bytes.fromhex(good), bytes.fromhex(bad))

    with p.Device.open(serial=a.controller) as dev:
        i3c, targets = start(dev, a.voltage)
        pid = bytes.fromhex(a.pid) if a.pid else next(
            (bytes(t.pid) for t in targets if t.dynamic_address == a.address), None)
        address = address_of(targets, pid) if pid else None
        if address is None:
            print(f"target not found; ENTDAA assigned {[(hex(t.dynamic_address), bytes(t.pid).hex()) for t in targets]}")
            return 1
        bcr = i3c.ccc.getbcr(address)
        controls = []
        if a.te == 5:  # the same CCCs, correctly formatted, must work
            controls.append(f"GETBCR/R answered {bcr:02X}h" if isinstance(bcr, int) else "GETBCR/R answered")
            if variant == "disec-r":
                i3c.ccc.disec_direct(address, p.I3cEvent.IBI)
                i3c.ccc.enec_direct(address, p.I3cEvent.IBI)  # put the event back as it was
                controls.append("DISEC/W and ENEC/W accepted")
        saved = None
        if a.te == 2:
            saved = i3c.sdr_read(address, len(write_check[1]), subaddress=bytes([write_check[0]]))
        time.sleep(a.pause)
        first, status, baseline, handling, final = {}, {}, {}, {}, 0
        for _ in range(a.rounds):
            if a.te == 2:  # a known value first, so a kept write with invalid parity shows on read-back
                i3c.sdr_write(address, bytes([write_check[0]]) + write_check[1])
            st = attempt(i3c.ccc.getstatus, address)  # also clears the bit, which reports since the last read
            count(baseline, ("set" if st[-1] & 0x20 else "clear") if isinstance(st, bytes) else st)
            frame = error_frame(a.te, variant, address, pid, write_check)
            if a.reference and a.te in (1, 2):
                del frame["tbit_byte"]  # the same frame, every T-bit correct
            i3c.error_injection_run(rate=FRAME_RATES[a.frame_rate], **frame)
            seen = attempt(i3c.ccc.getbcr, address)
            count(first, "answered" if seen == bcr else str(seen))
            if seen == bcr:
                st = attempt(i3c.ccc.getstatus, address)
                count(status, ("set" if st[-1] & 0x20 else "clear") if isinstance(st, bytes) else st)
            if a.te == 2:
                got = attempt(i3c.sdr_read, address, len(write_check[1]), subaddress=bytes([write_check[0]]))
                count(handling, f"holds {got.hex()}h" if isinstance(got, bytes) else got)
            if a.te in (0, 1):
                i3c.hdr_exit_pattern()
            if a.te in (3, 4):
                address = address_of(i3c.init_bus(), pid) or address
            final += attempt(i3c.ccc.getbcr, address) == bcr
            if a.te not in (3, 4) and seen != bcr:
                i3c.init_bus()  # put the bus back for the next round
        if saved is not None:
            i3c.sdr_write(address, bytes([write_check[0]]) + saved)
        label = f"TE{a.te}" + (f" {variant}" if variant else "") + (" reference frame" if a.reference else "")
        print(f"{label}, frame at {a.frame_rate} MHz, {a.voltage} mV, target {address:#04x} "
              f"(PID {pid.hex()}), {a.rounds} rounds")
        if controls:
            print(f"  controls: {'; '.join(controls)}")
        print(f"  0. GETSTATUS protocol-error bit before the frame: {baseline}")
        print(f"  1. first GETBCR after the frame: {first}; GETSTATUS protocol-error bit: {status}")
        if a.te == 2:
            print(f"  2. register {write_check[0]:02X}h, written {write_check[1].hex()}h then "
                  f"{write_check[2].hex()}h{'' if a.reference else ' with the bad T-bit'}: {handling}")
        print(f"  3. recovery ({RECOVERY[a.te]}): final GETBCR answered {final}/{a.rounds}")
    return 0 if final == a.rounds else 1


if __name__ == "__main__":
    sys.exit(main())
