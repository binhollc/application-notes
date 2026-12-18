#!/usr/bin/env python3
"""Tests for the Intel HEX parser in stm32_flash, and its pycosmicsdk mappings.

These cover the parts of the tool that can be tested without hardware. The
mapping checks run only when pycosmicsdk is installed.
Run with:  python test_hex_parser.py
"""

import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import stm32_flash  # noqa: E402
from stm32_flash import load_intel_hex, _merge_segments  # noqa: E402

EOF_RECORD = ":00000001FF"

failures = 0


def record(count, addr, rectype, payload):
    body = [count, (addr >> 8) & 0xFF, addr & 0xFF, rectype] + list(payload)
    body.append((-sum(body)) & 0xFF)
    return ":" + "".join("%02X" % b for b in body)


def data_record(addr, payload):
    return record(len(payload), addr, 0x00, payload)


def linear_record(upper):
    return record(2, 0, 0x04, [(upper >> 8) & 0xFF, upper & 0xFF])


def report(name, passed, detail=""):
    global failures
    if not passed:
        failures += 1
    print(f"  {'PASS' if passed else 'FAIL'}  {name}{'  ' + detail if detail else ''}")


def check(name, lines, expect=None, expect_error=None):
    path = os.path.join(tempfile.gettempdir(), "stm32_flash_hextest.hex")
    with open(path, "w") as fh:
        fh.write("\n".join(lines) + "\n")
    try:
        segments = load_intel_hex(path)
    except ValueError as exc:
        message = str(exc).split(": ", 1)[-1]
        report(name, bool(expect_error) and expect_error in message, f"-> {message}")
        return
    finally:
        try:
            os.unlink(path)
        except OSError:
            pass
    if expect_error:
        report(name, False, f"expected error {expect_error!r}, parsed {segments}")
    else:
        report(name, segments == expect, f"{[(hex(a), d.hex()) for a, d in segments]}")


def sdk_mappings():
    p = stm32_flash.p
    if p is None:
        print("\nSDK mappings: skipped, pycosmicsdk is not installed")
        return
    print("\nSDK mappings:")
    # The notes spell push-pull rates the way the earlier SDK did. Every one
    # of those names must reach the pycosmicsdk member with the same wire value.
    from pycosmicsdk.legacy._binho_4x import I2cTransferRate, I3cPushPullTransferRate
    bad = [m.name for m in I3cPushPullTransferRate
           if stm32_flash._push_pull_rate(m.name).value != m.value]
    report("every earlier push-pull name maps to the same rate", not bad, str(bad))
    report("pycosmicsdk push-pull names are accepted too",
           stm32_flash._push_pull_rate("PUSH_PULL_12_5_MHZ_DC_50")
           is p.I3cPushPullRate.PUSH_PULL_12_5_MHZ_DC_50)
    try:
        stm32_flash._push_pull_rate("PUSH_PULL_99_MHZ")
        report("an unknown push-pull name is refused", False)
    except stm32_flash.BootloaderError:
        report("an unknown push-pull name is refused", True)
    rates = stm32_flash.I2C_ON_I3C_RATES_HZ
    bad = [n for n in rates if n not in p.I2cOpenDrainRate.__members__]
    hz = {"_100KHz": 100_000, "_400KHz": 400_000, "_1MHz": 1_000_000,
          "_3_4MHz": 3_400_000, "_5MHz": 5_000_000}
    bad += [m.name for m in I2cTransferRate
            if getattr(p.I2cOpenDrainRate, min(rates, key=lambda n: abs(rates[n] - hz[m.name]))).value
            != m.value]
    report("legacy I2C rates on the I3C port keep their wire values", not bad, str(bad))
    every = list(p.I2cPullUp)
    pulsar = [m for m in every if m.name not in ("KOHM_3_3", "KOHM_4_7", "KOHM_10_0")]
    for ohms, members, want in [(1000, every, "KOHM_1_0"), (2200, every, "KOHM_2_2"),
                                (150, every, "OHM_150"), (4700, pulsar, "KOHM_4_0")]:
        got = stm32_flash._nearest_pullup(members, ohms).name
        report(f"pull-up {ohms} ohm picks {want}", got == want, got)
    report("GPIO, SPI mode and chip-select names resolve",
           all(hasattr(p.GpioPinNumber, f"PIN_{n}") for n in (1, 2))
           and all(hasattr(p.SpiMode, f"MODE_{n}") for n in range(4))
           and all(hasattr(p.SpiChipSelect, f"CS_{n}") for n in range(4)))
    report("IBI acceptance configuration builds",
           p.I3cTargetConfiguration(ibi_request=True, daa_use_entdaa=True).ibi_request)

    print("\nTransports, against pycosmicsdk's fake adapter (no hardware):")
    adapter_paths()


def adapter_paths():
    """Run Get Version through every transport against pycosmicsdk's fake adapter."""
    import pycosmicsdk as p
    from pycosmicsdk.testing import FakeAdapter, i3c_ibi
    sf = stm32_flash
    ACK, VER = sf.ACK_BYTE, 0x31

    def session(model, cls, **kw):
        fake = FakeAdapter(model=model, serial_number="TEST0001")
        real_open = p.Device.open
        p.Device.open = lambda **_: fake.open()
        try:
            adapter = cls(serial="TEST0001", **kw)
            adapter.open()
        finally:
            p.Device.open = real_open
        return fake, adapter

    def run(name, fake, adapter, make, check_calls):
        try:
            got = make().get_version()
            ok, detail = got == VER and check_calls(fake), f"version 0x{got:02X}"
        except Exception as exc:  # noqa: BLE001 - report, do not stop the run
            ok, detail = False, f"{type(exc).__name__}: {exc}"
        finally:
            adapter.close()
        report(name, ok, detail)

    # I2C on the dedicated port: the first status poll is NACKed (target busy)
    # and must be retried, as on hardware.
    for model, cls, kw, read in [
            (p.DeviceModel.PULSAR, sf.PulsarAdapter, {"i2c_bus": "B"}, "i2c_read"),
            (p.DeviceModel.SUPERNOVA, sf.SupernovaAdapter, {}, "i2c_read"),
            (p.DeviceModel.SUPERNOVA, sf.SupernovaAdapter, {"i2c_port": "i3c"},
             "i3c_legacy_i2c_read")]:
        fake, adapter = session(model, cls, **kw)
        fake.fails(read, p.StatusCode.FW_I2C_NACK_ADDRESS
                   if read == "i2c_read" else p.StatusCode.FW_I3C_NACK_ADDRESS, times=1)
        for byte in (ACK, VER, ACK):
            fake.returns(read, bytes([byte]), times=1)
        adapter.i2c_init(100_000, 1000)
        port = kw.get("i2c_port", "dedicated")
        run(f"I2C Get Version, {model.name.lower()} {port} port{' bus B' if 'i2c_bus' in kw else ''}",
            fake, adapter, lambda: sf.I2cBootloader(adapter, 0x67),
            lambda f: len(f.calls_to(read)) == 4 and (
                "i2c_bus" not in kw or f.calls_to(read)[0].args[0] == p.I2cBus.B.value))

    # I3C: status arrives as an IBI raised after each write.
    fake, adapter = session(p.DeviceModel.SUPERNOVA, sf.SupernovaAdapter)
    # The command ACK and, once the version byte is read, the trailing ACK.
    fake.responds("i3c_sdr_write", lambda call: [
        fake.publish(i3c_ibi(address=0x08, payload=bytes([ACK]))) for _ in range(2)])
    fake.returns("i3c_sdr_read", bytes([VER]))
    adapter.i3c_init("PUSH_PULL_2_5_MHZ_25_DC", "OPEN_DRAIN_1_MHZ", 3300)
    run("I3C Get Version, status by IBI", fake, adapter,
        lambda: sf.I3cBootloader(adapter, 0x08),
        lambda f: [c.args for c in f.calls_to("i3c_sdr_write")] == [(0x08, b"", b"\x01\xfe", 0)])  # no 7Eh header

    # SPI: command, poll for ACK, ACK back, dummy + reply, trailing ACK.
    for model, cls in [(p.DeviceModel.PULSAR, sf.PulsarAdapter),
                       (p.DeviceModel.SUPERNOVA, sf.SupernovaAdapter)]:
        fake, adapter = session(model, cls)
        script = iter([[], [ACK], [], [sf.SPI_BUSY_BYTE, VER], [ACK], []])
        fake.responds("spi_transfer", lambda call: bytes(
            (next(script) + [sf.SPI_BUSY_BYTE] * 64)[:call.args[1]]))
        adapter.spi_init(1_000_000)
        run(f"SPI Get Version, {model.name.lower()}", fake, adapter,
            lambda: sf.SpiBootloader(adapter), lambda f: len(f.calls_to("spi_transfer")) == 6)


def main():
    print("Intel HEX parsing:")
    check("simple data record",
          [data_record(0, b"\xde\xad\xbe\xef"), EOF_RECORD],
          expect=[(0, b"\xde\xad\xbe\xef")])
    check("extended linear address applies",
          [linear_record(0x0800), data_record(0, b"\xde\xad\xbe\xef"), EOF_RECORD],
          expect=[(0x08000000, b"\xde\xad\xbe\xef")])
    check("contiguous records merge",
          [linear_record(0x0800), data_record(0, b"\x12\x34"),
           data_record(2, b"\x56\x78"), EOF_RECORD],
          expect=[(0x08000000, b"\x12\x34\x56\x78")])
    check("a gap keeps segments separate",
          [linear_record(0x0800), data_record(0, b"\x12\x34"),
           data_record(0x10, b"\x56\x78"), EOF_RECORD],
          expect=[(0x08000000, b"\x12\x34"), (0x08000010, b"\x56\x78")])
    check("out-of-order records are sorted",
          [linear_record(0x0800), data_record(0x10, b"\x56\x78"),
           data_record(0, b"\x12\x34"), EOF_RECORD],
          expect=[(0x08000000, b"\x12\x34"), (0x08000010, b"\x56\x78")])
    check("records after EOF are ignored",
          [data_record(0, b"\x12\x34"), EOF_RECORD, data_record(0x20, b"\xff\xff")],
          expect=[(0, b"\x12\x34")])
    check("start-address record is skipped",
          [data_record(0, b"\x12\x34"),
           record(4, 0, 0x05, [0x08, 0x00, 0x0A, 0x79]), EOF_RECORD],
          expect=[(0, b"\x12\x34")])

    print("\nMalformed input is rejected cleanly:")
    check("truncated record", [":10000000FFFFFFFF"],
          expect_error="does not match record")
    check("bad checksum", [":04000000DEADBEEF00"],
          expect_error="checksum mismatch")
    check("missing leading colon", ["04000000DEADBEEF35"],
          expect_error="does not start")
    check("odd-length hex", [":04000000DEADBEEF3"],
          expect_error="invalid hex")
    check("no data records", [""],
          expect_error="no data records")
    check("unsupported record type", [record(4, 0, 0x0A, b"\xde\xad\xbe\xef")],
          expect_error="unsupported record type")

    print("\nSegment merging:")
    for name, given, want in [
        ("sorts by address", [(0x10, b"cd"), (0x00, b"ab")],
         [(0x00, b"ab"), (0x10, b"cd")]),
        ("merges adjacent segments", [(0x00, b"ab"), (0x02, b"cd")],
         [(0x00, b"abcd")]),
        ("handles empty input", [], []),
    ]:
        report(name, _merge_segments(list(given)) == want)

    sdk_mappings()

    print()
    if failures:
        print(f"{failures} test(s) failed")
        return 1
    print("all tests passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
