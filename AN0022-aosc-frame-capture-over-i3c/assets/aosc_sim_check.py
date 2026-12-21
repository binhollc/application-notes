"""Run aosc_otm_capture.capture() against a simulated AOSC sensor, with no hardware.

This public version omits CSI-2 details that are in the MIPI CSI-2 specification.
MIPI Alliance member organizations may request the complete AOSC reference
implementation by contacting techsupport@binho.io and referencing application note
AN0022. Please include your organization name and the CSI-2 specification revision
applicable to your implementation. The simulation fills the capture script's CSI-2
VALUES with the synthetic values in SIM_VALUES, which are NOT the CSI-2 values: it
checks the script's logic, not conformance to the specification.

A stand-in for the pycosmicsdk module plays both the Supernova and the sensor: ODF
makes a frame ready and raises the Frame Start IBI, and TPP (SDR) or HDR-DDR reads
drain an OTM frame that carries padding, ISPB and a CRC as configured. Each case
checks that every pixel arrives, that the CRC verdict is right, and that the script
reads exactly the frame, no more and no less.

Use it to check a change to the capture script, or to develop the code that consumes
frames (the on_frame callback) before a sensor is available.

Run:  python aosc_sim_check.py              (uses aosc_otm_capture.py next to this file)
      python aosc_sim_check.py --show       (also prints the capture script's own output)
"""

import asyncio
import contextlib
import enum
import importlib.util
import io
import sys
import tempfile
import types
from pathlib import Path

SCRIPT = Path(__file__).with_name("aosc_otm_capture.py")
SENSOR_DA = 0x09

# Synthetic, test-only protocol values (NOT the CSI-2 values). The layout and CRC
# values come from the capture script's own SYNTHETIC set.
SIM_VALUES = dict(
    AOSC_CCC=0xE7, DB_TPP=0x2A, DB_ODF=0x55, DB_HDR_CODE=0x61, HDR_READ_BIT=0x20, MDB_OTM=0x5A,
    IBI_FRAME_START=0x21, IBI_INTERNAL_ERROR=0x37, IBI_FRAME_RESTART=0x42, IBI_FIFO_UNDERRUN=0x58,
    IBI_FIFO_OVERRUN=0x6C, CTRL_ENABLE=0x0004, CTRL_OTM=0x0010, CTRL_CSF=0x0040, CTRL_ISPB=0x0200,
    CTRL_CRC=0x1000, CTRL_REG_BYTES=4,
)


def load_script():
    spec = importlib.util.spec_from_file_location("aosc_otm_capture", SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class SimSensor:
    """An AOSC sensor in OTM mode. Frame n is a diagonal gradient offset by n."""

    def __init__(self, aosc, corrupt_frame=None, error_ibi=None):
        self.aosc, self.corrupt_frame = aosc, corrupt_frame
        self.error_ibi, self.raise_ibi = error_ibi, None    # (frame, code): IBI on its first read
        self.frames_made, self.fifo, self.reads_this_frame = 0, b"", 0
        self.control_writes, self.aosc_ccc, self.reads = [], [], []

    def lines(self, n):
        w, h = self.aosc.PIXELS_PER_LINE, self.aosc.LINES_PER_FRAME
        return [bytes((n * 7 + y * 3 + x) & 0xFF for x in range(w)) for y in range(h)]

    def otm_bytes(self, n):
        a, body = self.aosc, b""
        for y, line in enumerate(self.lines(n)):
            if y and a.ISPB_ENABLED:
                body += a.ISPB_FILL * (y % 3) + a.ISPB_END            # a varying amount of ISPB
            body += line + bytes(-len(line) % a.LP_ALIGN)            # pad to the Long Packet alignment
        if a.CRC_ENABLED:
            body += a.crc(body).to_bytes(a.CRC_BITS // 8, a.CRC_BYTE_ORDER)
        if n == self.corrupt_frame:
            body = body[:10] + bytes([body[10] ^ 0xFF]) + body[11:]
        return body

    def read(self, n):
        if self.error_ibi and self.error_ibi[0] == self.frames_made - 1 and not self.reads_this_frame:
            self.raise_ibi(bytes([self.aosc.MDB_OTM, self.error_ibi[1]]))
        self.reads_this_frame += 1
        chunk, self.fifo = self.fifo[:n], self.fifo[n:]
        self.reads.append(len(chunk))
        return chunk.ljust(n, b"\x00")


def make_sdk(sensor):
    """A minimal pycosmicsdk with only what aosc_otm_capture.py calls."""
    sdk = types.ModuleType("pycosmicsdk")

    class I3cTransferDirection(enum.Enum):
        WRITE = 0
        READ = 1

    class I3cIbiNotification:
        def __init__(self, address, payload):
            self.address, self.payload = address, payload

    sdk.I3cTransferDirection = I3cTransferDirection
    sdk.I3cIbiNotification = I3cIbiNotification
    sdk.DeviceModel = types.SimpleNamespace(SUPERNOVA="SUPERNOVA")
    sdk.I2cOpenDrainRate = types.SimpleNamespace(FAST_MODE="FAST_MODE")
    sdk.I3cEvent = types.SimpleNamespace(IBI="IBI")
    sdk.I3cPushPullRate = {sensor.aosc.PUSH_PULL: sensor.aosc.PUSH_PULL}
    sdk.I3cOpenDrainRate = {sensor.aosc.OPEN_DRAIN: sensor.aosc.OPEN_DRAIN}
    sdk.I3cTargetConfiguration = lambda **kw: kw

    class Ccc:
        def __init__(self, dev):
            self.dev = dev

        async def enec_direct(self, address, events):
            pass

        async def transfer(self, ccc, address, direction, *, data=b"", length=0, def_byte=None):
            a = sensor.aosc
            assert ccc == a.AOSC_CCC and address == SENSOR_DA
            if direction is I3cTransferDirection.WRITE:
                sensor.aosc_ccc.append(def_byte)
                if def_byte == a.DB_ODF:                         # ODF: expose, then Frame Start IBI
                    sensor.fifo = sensor.otm_bytes(sensor.frames_made)
                    sensor.frames_made += 1
                    sensor.reads_this_frame = 0
                    asyncio.get_running_loop().call_later(0.002, self.dev.raise_ibi,
                                                              bytes([a.MDB_OTM, a.IBI_FRAME_START]))
                return b""
            assert def_byte == a.DB_TPP and 0 < length <= 255, "TPP read outside 1..255 bytes"
            await asyncio.sleep(0)                               # let a pending IBI callback run
            return sensor.read(length)

    class I3c:
        def __init__(self, dev):
            self.ccc = Ccc(dev)

        async def set_voltage(self, voltage_mv):
            pass

        async def bring_up(self, **rates):
            pass

        async def init_bus(self):
            return [types.SimpleNamespace(static_address=0x10, dynamic_address=SENSOR_DA,
                                          pid=bytes(range(1, 7)), bcr=0x06, dcr=0x00)]

        async def set_target_configuration(self, address, config):
            assert config.get("ibi_request"), "IBIs not accepted from the sensor"

        async def sdr_write(self, address, data, subaddress):
            if int.from_bytes(subaddress, "big") == sensor.aosc.REG_AOSC_CONTROL:
                sensor.control_writes.append(int.from_bytes(data, sensor.aosc.CCI_BYTE_ORDER))

        async def hdr_ddr_read(self, address, command, length):
            assert command & sensor.aosc.HDR_READ_BIT, "HDR-DDR read command without the read bit"
            assert 0 < length <= 1024 and length % 2 == 0, "HDR-DDR read must be 2..1024 even bytes"
            await asyncio.sleep(0)
            return sensor.read(length)

    class Device:
        def __init__(self):
            self.subscribers = []
            Device.last = self

        def i3c(self):
            return I3c(self)

        def subscribe(self, kind, callback, where=None):
            self.subscribers.append((callback, where))

        def raise_ibi(self, payload):
            note = I3cIbiNotification(SENSOR_DA, payload)
            for callback, where in self.subscribers:
                if where is None or where(note):
                    asyncio.ensure_future(callback(note))

        async def __aenter__(self):
            return self

        async def __aexit__(self, *exc):
            return False

    class AsyncDevice:
        @staticmethod
        def open(**kwargs):
            return Device()

    sdk.AsyncDevice = AsyncDevice
    sensor.raise_ibi = lambda payload: Device.last.raise_ibi(payload)
    return sdk


def run_case(name, *, transport, width, height, ispb, crc, frames=3, corrupt=None, error_ibi=None, save=False,
             show=False):
    aosc = load_script()
    aosc.TRANSPORT, aosc.PIXELS_PER_LINE, aosc.LINES_PER_FRAME = transport, width, height
    aosc.BITS_PER_PIXEL, aosc.ISPB_ENABLED, aosc.CRC_ENABLED = 8, ispb, crc
    aosc.FRAMES, aosc.SAVE_TO_DISK = frames, save
    aosc.REG_AOSC_CONTROL = 0x3000                                # any address; the script needs one set
    vars(aosc).update(aosc.SYNTHETIC, **SIM_VALUES)
    aosc.OUTPUT_DIR = Path(tempfile.mkdtemp()) / "aosc_frames"
    sensor = SimSensor(aosc, corrupt, error_ibi)
    sys.modules["pycosmicsdk"] = make_sdk(sensor)

    delivered = []
    log = io.StringIO()
    with contextlib.redirect_stdout(log):
        result = asyncio.run(aosc.capture(on_frame=lambda fr: delivered.append(fr.index)))

    want = [i for i in range(frames) if not error_ibi or i != error_ibi[0]]    # error IBI: frame discarded
    assert [fr.index for fr in result] == want == delivered, f"{name}: frames {delivered}"
    for fr in result:
        if fr.index != corrupt:
            assert fr.pixels == b"".join(sensor.lines(fr.index)), f"{name}: frame {fr.index} pixels differ"
        want_crc = None if not crc else fr.index != corrupt
        assert fr.crc_ok is want_crc, f"{name}: frame {fr.index} CRC {fr.crc_ok}, expected {want_crc}"
    assert sensor.fifo == b"", f"{name}: {len(sensor.fifo)} bytes left unread"
    assert sensor.control_writes == [aosc.aosc_control_value(), 0], f"{name}: AOSC_CONTROL {sensor.control_writes}"
    assert (aosc.DB_HDR_CODE in sensor.aosc_ccc) == (transport == "HDR_DDR"), f"{name}: HDR code command sent with {transport}"
    if save:
        written = sorted(p.name for p in aosc.OUTPUT_DIR.iterdir())
        assert len(written) == 2 * frames, f"{name}: wrote {written}"

    crc_text = "off" if not crc else " ".join("ok" if fr.crc_ok else "ERROR" for fr in result)
    if error_ibi:
        crc_text += f", frames {delivered}"
    print(f"PASS  {name:28} {len(sensor.reads) // frames:3d} reads, max {max(sensor.reads):3d} B, CRC {crc_text}")
    if show:
        print(log.getvalue(), end="")


def main():
    show = "--show" in sys.argv
    run_case("SDR, 320x240 RAW8, CRC", transport="SDR", width=320, height=240, ispb=False, crc=True)
    run_case("HDR-DDR, 320x240 RAW8, CRC", transport="HDR_DDR", width=320, height=240, ispb=False, crc=True)
    run_case("SDR, 81x7, ISPB, CRC", transport="SDR", width=81, height=7, ispb=True, crc=True)
    run_case("HDR-DDR, 81x7, ISPB, no CRC", transport="HDR_DDR", width=81, height=7, ispb=True,
             crc=False)
    run_case("SDR, 80x60, frame 1 corrupt", transport="SDR", width=80, height=60, ispb=False, crc=True,
             corrupt=1)
    run_case("SDR, 80x60, SAVE_TO_DISK", transport="SDR", width=80, height=60, ispb=False, crc=True, save=True,
             show=show)
    v = SIM_VALUES
    for code, what in ((v["IBI_INTERNAL_ERROR"], "internal error"), (v["IBI_FRAME_RESTART"], "frame restart"),
                       (v["IBI_FIFO_UNDERRUN"], "FIFO underrun"), (v["IBI_FIFO_OVERRUN"], "FIFO overrun")):
        run_case(f"SDR, 80x60, {what}", transport="SDR", width=80, height=60, ispb=False,
                 crc=True, error_ibi=(1, code))
    run_case("HDR-DDR, 80x60, FIFO overrun", transport="HDR_DDR", width=80, height=60, ispb=False,
             crc=True, error_ibi=(1, v["IBI_FIFO_OVERRUN"]))
    run_case("HDR-DDR, no CRC, overrun", transport="HDR_DDR", width=80, height=60, ispb=False,
             crc=False, error_ibi=(1, v["IBI_FIFO_OVERRUN"]))
    print("all cases passed")


if __name__ == "__main__":
    main()
