"""Capture MIPI CSI-2 AOSC frames (Optimal Transport Mode) with a Binho Supernova.

This public version omits CSI-2 details that are in the MIPI CSI-2 specification.
MIPI Alliance member organizations may request the complete AOSC reference
implementation by contacting techsupport@binho.io and referencing application note
AN0022. Please include your organization name and the CSI-2 specification revision
applicable to your implementation. Until the CSI-2 VALUES block below is filled in,
capture() refuses to run; --selftest and aosc_sim_check.py use synthetic, non-spec
values.

Supernova is the I3C controller (the VDSP role); the sensor is the AOSC target.
Per frame: ODF -> wait for the Frame Start IBI -> read the Long Packets
(HDR-DDR or SDR TPP) -> strip padding/ISPB -> check the optional CRC.

Fill in the SETTINGS block below with your sensor's values (CCI register
addresses, frame geometry, T_RESP, HDR read code), and the CSI-2 VALUES block
from the AOSC sections of the MIPI CSI-2 specification.

Requirements: Python 3.10+, `pip install --upgrade pycosmicsdk` (tested with 1.11.1).
Run:          python aosc_otm_capture.py
Offline check (no hardware): python aosc_otm_capture.py --selftest

Use from your own code (e.g. to stream into another viewer): frames are returned
as a list of `Frame` objects, and `on_frame` is called as each one completes.

    frames = await capture(on_frame=lambda fr: viewer.show(fr.pixels, fr.width, fr.height))
    frames[0].lines   # list[bytes], one entry per Long Packet
    frames[0].pixels  # bytes, the whole frame, row-major

Known limits of this script with Supernova today:
  * HDR-DDR reads are issued in chunks of at most 504 bytes, with an HDR exit
    between chunks (firmware 4.7.3 loses data on longer DDR reads above
    about 6 MHz); SDR TPP reads are chunked at 255 bytes (one CCC each).
    If your sensor requires the whole frame in a single TPP/HDR read, tell us.
  * The host reacts to the Frame Start IBI over USB, so the IBI-to-read delay is
    in the millisecond range. A frame during which the sensor reports an error
    IBI (internal error, frame restart, FIFO underrun or overrun) is discarded:
    it is not returned and on_frame is not called; capture goes on with the next.
"""

import asyncio
import inspect
import sys
import time
from dataclasses import dataclass
from pathlib import Path

# ============================== SETTINGS ====================================

# --- Bus -------------------------------------------------------------------
BUS_VOLTAGE_MV = 1800             # I/O voltage of the sensor's I3C interface
PUSH_PULL = "PUSH_PULL_12_5_MHZ_DC_50"   # any pycosmicsdk.I3cPushPullRate name
OPEN_DRAIN = "OPEN_DRAIN_1_MHZ"          # any pycosmicsdk.I3cOpenDrainRate name
TARGET_PID = None                 # e.g. "0236414f5343": pick the sensor by its 48-bit
                                  # Provisioned ID (hex); None = the only target found

# --- CCI registers (addresses and widths from your sensor datasheet) --------
CCI_ADDRESS_BYTES = 2             # register address size sent before the data
CCI_BYTE_ORDER = "big"            # byte order of multi-byte register values
REG_AOSC_CONTROL = None           # required: register address from the datasheet
REG_AOSC_ISPB_IBI_WM = None       # optional (None = leave at reset value)
REG_AOSC_EHDR_RATE_BPS = None     # optional

# Vendor-specific writes applied before AOSC is enabled, e.g. mode/resolution
# select: [(register, b"\x01"), ...]
VENDOR_INIT_WRITES: list[tuple[int, bytes]] = []

# --- AOSC configuration (REG_AOSC_CONTROL fields) ---------------------------
CONTINUOUS_STREAMING = False      # False = ODF mode, True = CSF mode (frame squelching
                                  # is not supported)
ISPB_ENABLED = False              # dynamic ISPB between Long Packets
CRC_ENABLED = True                # sensor appends a CRC to the frame
ISPB_IBI_WATERMARK = 0x0000       # value for REG_AOSC_ISPB_IBI_WM
EHDR_RATE_BPS = 12_500_000        # value for REG_AOSC_EHDR_RATE_BPS

# --- Frame geometry -----------------------------------------------------------
LINES_PER_FRAME = 240             # number of Long Packets per frame (QVGA RAW8: 320x240)
PIXELS_PER_LINE = 320
BITS_PER_PIXEL = 8                # 8 also writes a viewable .pgm next to the .bin

# --- Transport --------------------------------------------------------------
TRANSPORT = "HDR_DDR"             # "HDR_DDR" or "SDR": use what your target supports
HDR_READ_COMMAND = 0x01           # 7-bit HDR-DDR read code set on the sensor (non-zero)

# --- Run --------------------------------------------------------------------
FRAMES = 10
T_RESP_US = None                  # sensor's response-time requirement from its datasheet, us (printed only, not enforced)
FRAME_START_TIMEOUT_S = 2.0
SAVE_TO_DISK = True               # False = frames only live in the returned list
OUTPUT_DIR = Path("aosc_frames")
DISABLE_AOSC_ON_EXIT = True

# ============================== CSI-2 VALUES ================================
# Every value here comes from the AOSC sections of the MIPI CSI-2 specification
# (MIPI members). None = not filled in; capture() refuses to run until all are set.

AOSC_CCC = None                   # direct CCC that carries the AOSC commands
DB_TPP = None                     # defining byte: TPP (SDR frame read)
DB_ODF = None                     # defining byte: ODF (request a frame)
DB_HDR_CODE = None                  # defining byte: set the HDR-DDR read code
HDR_READ_BIT = None               # OR'ed into HDR_READ_COMMAND for the HDR-DDR read
MDB_OTM = None                    # mandatory data byte of AOSC OTM IBIs
IBI_FRAME_START = None            # IBI event codes (byte after the MDB)
IBI_INTERNAL_ERROR = None
IBI_FRAME_RESTART = None
IBI_FIFO_UNDERRUN = None
IBI_FIFO_OVERRUN = None
CTRL_ENABLE = None                # REG_AOSC_CONTROL field masks, already shifted
CTRL_OTM = None                   # transport mode field value for OTM, already shifted
CTRL_CSF = None
CTRL_ISPB = None
CTRL_CRC = None
CTRL_REG_BYTES = None             # register widths, in bytes
WM_REG_BYTES = None               # (only needed when REG_AOSC_ISPB_IBI_WM is set)
EHDR_REG_BYTES = None             # (only needed when REG_AOSC_EHDR_RATE_BPS is set)
LP_ALIGN = None                   # a Long Packet is padded to a multiple of this many bytes
ISPB_FILL = None                  # bytes: one ISPB filler word
ISPB_END = None                   # bytes: the word that ends ISPB (same length as ISPB_FILL)
CRC_BITS = None                   # CRC width
CRC_POLY = None                   # polynomial, in the form the bit loop in crc() uses
CRC_INIT = None
CRC_REFLECTED = None              # True = least significant bit first
CRC_BYTE_ORDER = None             # "big" or "little", as the CRC is sent

REQUIRED = ["AOSC_CCC", "DB_TPP", "DB_ODF", "DB_HDR_CODE", "HDR_READ_BIT", "MDB_OTM",
            "IBI_FRAME_START", "IBI_INTERNAL_ERROR", "IBI_FRAME_RESTART", "IBI_FIFO_UNDERRUN",
            "IBI_FIFO_OVERRUN", "CTRL_ENABLE", "CTRL_OTM", "CTRL_CSF", "CTRL_ISPB", "CTRL_CRC",
            "CTRL_REG_BYTES", "LP_ALIGN", "ISPB_FILL", "ISPB_END", "CRC_BITS", "CRC_POLY",
            "CRC_INIT", "CRC_REFLECTED", "CRC_BYTE_ORDER"]

# ============================================================================

HDR_DDR_MAX_READ = 504            # HDR-DDR read size validated with the tested firmware; not an I3C or AOSC limit
SDR_TPP_MAX_READ = 255


def missing_values(extra=()) -> list[str]:
    return [n for n in (*REQUIRED, *extra) if globals()[n] is None]


def ibi_names() -> dict:
    return {IBI_FRAME_START: "Frame Start", IBI_INTERNAL_ERROR: "Internal Error",
            IBI_FRAME_RESTART: "Frame Restart", IBI_FIFO_UNDERRUN: "FIFO Underrun",
            IBI_FIFO_OVERRUN: "FIFO Overrun"}


def crc(data: bytes) -> int:
    """Bitwise CRC with the CRC_* parameters."""
    mask, value = (1 << CRC_BITS) - 1, CRC_INIT
    for byte in data:
        if CRC_REFLECTED:
            value ^= byte
            for _ in range(8):
                value = (value >> 1) ^ CRC_POLY if value & 1 else value >> 1
        else:
            value ^= byte << (CRC_BITS - 8)
            for _ in range(8):
                value = ((value << 1) ^ CRC_POLY) & mask if value >> (CRC_BITS - 1) & 1 else (value << 1) & mask
    return value


def parse_otm(buf: bytes, pixel_bytes: int, lines: int, ispb: bool, has_crc: bool):
    """Parse one OTM frame from the bytes read so far.

    Returns (line_payloads, crc_ok, 0) once the frame is complete, or
    (None, None, need) where need is the minimum number of bytes still to read,
    so the caller never reads past the end of the frame.
    """
    lp_len = -(-pixel_bytes // LP_ALIGN) * LP_ALIGN   # Long Packet plus its pad bytes
    word = len(ISPB_END)
    tail = CRC_BITS // 8 if has_crc else 0

    def rest(after_line: int) -> int:                 # minimum bytes after LP `after_line`
        left = lines - 1 - after_line
        return left * lp_len + (word * left if ispb else 0) + tail

    pos, out = 0, []
    for i in range(lines):
        if i and ispb:
            while True:
                if pos + word > len(buf):
                    return None, None, pos + word - len(buf) + lp_len + rest(i)
                got = buf[pos:pos + word]
                pos += word
                if got == ISPB_END:
                    break
                if got != ISPB_FILL:
                    raise ValueError(f"bad ISPB before line {i}: {got.hex()} at byte {pos - word}")
        if pos + lp_len > len(buf):
            return None, None, pos + lp_len - len(buf) + rest(i)
        out.append(buf[pos:pos + pixel_bytes])
        pos += lp_len
    if not has_crc:
        return out, None, 0
    if pos + tail > len(buf):
        return None, None, pos + tail - len(buf)
    return out, crc(buf[:pos]) == int.from_bytes(buf[pos:pos + tail], CRC_BYTE_ORDER), 0


def aosc_control_value() -> int:
    return (CTRL_ENABLE | CTRL_OTM | (CTRL_CSF if CONTINUOUS_STREAMING else 0)
            | (CTRL_ISPB if ISPB_ENABLED else 0) | (CTRL_CRC if CRC_ENABLED else 0))


@dataclass
class Frame:
    index: int
    lines: list[bytes]              # one entry per Long Packet, padding stripped
    crc_ok: bool | None             # None when CRC_ENABLED is False
    elapsed_s: float                # first read to last read (host side)
    ibi_to_read_us: float           # Frame Start IBI to first read (host side)
    width: int = 0
    height: int = 0
    bpp: int = 0

    @property
    def pixels(self) -> bytes:
        return b"".join(self.lines)


async def capture(on_frame=None, into: list[Frame] | None = None) -> list[Frame]:
    """Capture FRAMES frames. Returns them; `on_frame(frame)` (sync or async) fires per frame.

    Frames with no Frame Start IBI, or with an error IBI during the read, are skipped,
    so len(result) can be < FRAMES. CRC mismatches are kept, with crc_ok False.
    Pass your own list as `into` to keep the frames captured so far if capture() raises.
    """

    pixel_bytes = (PIXELS_PER_LINE * BITS_PER_PIXEL + 7) // 8
    if REG_AOSC_CONTROL is None:
        raise SystemExit("REG_AOSC_CONTROL is not set: put the AOSC control register address "
                         "from the sensor datasheet in SETTINGS")
    missing = missing_values([n for n, reg in (("WM_REG_BYTES", REG_AOSC_ISPB_IBI_WM),
                                               ("EHDR_REG_BYTES", REG_AOSC_EHDR_RATE_BPS)) if reg is not None])
    if missing:
        raise SystemExit("CSI-2 VALUES not filled in: " + ", ".join(missing) +
                         ". This public version omits them; take them from the MIPI CSI-2 "
                         "specification, or ask Binho for the MIPI-member version.")
    if TRANSPORT not in ("HDR_DDR", "SDR"):
        raise SystemExit(f"TRANSPORT must be 'HDR_DDR' or 'SDR', not {TRANSPORT!r}")
    if TRANSPORT == "HDR_DDR" and not 0 < HDR_READ_COMMAND < 0x80:
        raise SystemExit("HDR_READ_COMMAND must be a non-zero 7-bit value")
    from pycosmicsdk import (
        AsyncDevice, DeviceModel, I2cOpenDrainRate, I3cEvent, I3cIbiNotification,
        I3cOpenDrainRate, I3cPushPullRate, I3cTargetConfiguration, I3cTransferDirection,
    )
    if SAVE_TO_DISK:
        OUTPUT_DIR.mkdir(exist_ok=True)

    async with AsyncDevice.open(model=DeviceModel.SUPERNOVA) as dev:
        i3c = dev.i3c()
        await i3c.set_voltage(voltage_mv=BUS_VOLTAGE_MV)
        await i3c.bring_up(
            push_pull_rate=I3cPushPullRate[PUSH_PULL],
            open_drain_rate=I3cOpenDrainRate[OPEN_DRAIN],
            i2c_open_drain_rate=I2cOpenDrainRate.FAST_MODE,
        )
        targets = await i3c.init_bus()
        for t in targets:
            print(f"target: dynamic 0x{t.dynamic_address:02x} "
                  f"PID {t.pid.hex()} BCR 0x{t.bcr:02x} DCR 0x{t.dcr:02x}")
        if TARGET_PID is not None:
            targets = [t for t in targets if t.pid.hex() == TARGET_PID.lower()]
        if len(targets) != 1:
            raise RuntimeError(f"expected exactly one sensor, found {len(targets)}; set TARGET_PID")
        addr = targets[0].dynamic_address

        async def cci_write(reg: int, data: bytes) -> None:
            await i3c.sdr_write(addr, data, subaddress=reg.to_bytes(CCI_ADDRESS_BYTES, "big"))

        async def aosc_ccc(def_byte: int, data: bytes = b"") -> None:
            await i3c.ccc.transfer(AOSC_CCC, addr, I3cTransferDirection.WRITE,
                                   data=data, def_byte=def_byte)

        # IBIs reach the host only when the controller accepts them (device table)
        # AND the target has them enabled (ENEC).
        await i3c.set_target_configuration(addr, I3cTargetConfiguration(ibi_request=True))
        await i3c.ccc.enec_direct(addr, I3cEvent.IBI)

        ibis: asyncio.Queue = asyncio.Queue()

        async def on_ibi(n) -> None:
            ibis.put_nowait((time.perf_counter(), bytes(n.payload)))

        dev.subscribe(I3cIbiNotification, on_ibi, where=lambda n: n.address == addr)

        for reg, data in VENDOR_INIT_WRITES:
            await cci_write(reg, data)
        if REG_AOSC_ISPB_IBI_WM is not None:
            await cci_write(REG_AOSC_ISPB_IBI_WM, ISPB_IBI_WATERMARK.to_bytes(WM_REG_BYTES, CCI_BYTE_ORDER))
        if REG_AOSC_EHDR_RATE_BPS is not None:
            await cci_write(REG_AOSC_EHDR_RATE_BPS, EHDR_RATE_BPS.to_bytes(EHDR_REG_BYTES, CCI_BYTE_ORDER))
        if TRANSPORT == "HDR_DDR":
            await aosc_ccc(DB_HDR_CODE, bytes([HDR_READ_COMMAND]))
        await cci_write(REG_AOSC_CONTROL, aosc_control_value().to_bytes(CTRL_REG_BYTES, CCI_BYTE_ORDER))
        print(f"REG_AOSC_CONTROL = 0x{aosc_control_value():0{2 * CTRL_REG_BYTES}x}, transport {TRANSPORT}")

        async def read_chunk(n: int) -> bytes:
            if TRANSPORT == "HDR_DDR":
                return await i3c.hdr_ddr_read(addr, HDR_READ_BIT | HDR_READ_COMMAND, min(n, HDR_DDR_MAX_READ))
            return await i3c.ccc.transfer(AOSC_CCC, addr, I3cTransferDirection.READ,
                                          length=min(n, SDR_TPP_MAX_READ), def_byte=DB_TPP)

        async def wait_frame_start() -> float | None:
            deadline = time.perf_counter() + FRAME_START_TIMEOUT_S
            while (left := deadline - time.perf_counter()) > 0:
                try:
                    t, payload = await asyncio.wait_for(ibis.get(), left)
                except asyncio.TimeoutError:
                    break
                if payload[:2] == bytes([MDB_OTM, IBI_FRAME_START]):
                    return t
                print(f"  IBI {payload.hex()} ({describe_ibi(payload)}) while waiting for Frame Start")
            return None

        frames: list[Frame] = [] if into is None else into
        try:
            for f in range(FRAMES):
                if not CONTINUOUS_STREAMING:
                    await aosc_ccc(DB_ODF)
                t_ibi = await wait_frame_start()
                if t_ibi is None:
                    print(f"frame {f}: no Frame Start IBI within {FRAME_START_TIMEOUT_S} s")
                    continue
                buf, need, t0 = b"", 1, None
                while need:
                    _, _, need = parse_otm(buf, pixel_bytes, LINES_PER_FRAME, ISPB_ENABLED, CRC_ENABLED)
                    if need:
                        t0 = t0 or time.perf_counter()
                        chunk = await read_chunk(need + (need & 1 if TRANSPORT == "HDR_DDR" else 0))
                        if not chunk:
                            raise RuntimeError("sensor returned no data")
                        buf += chunk
                elapsed = time.perf_counter() - t0
                lines, crc_ok, _ = parse_otm(buf, pixel_bytes, LINES_PER_FRAME, ISPB_ENABLED, CRC_ENABLED)
                resp_us = (t0 - t_ibi) * 1e6
                bad = False
                while not ibis.empty():
                    _, p = ibis.get_nowait()
                    print(f"  IBI during frame: {p.hex()} ({describe_ibi(p)})")
                    bad |= len(p) >= 2 and p[0] == MDB_OTM and p[1] in (IBI_INTERNAL_ERROR, IBI_FRAME_RESTART, IBI_FIFO_UNDERRUN, IBI_FIFO_OVERRUN)
                if bad:
                    print(f"frame {f}: discarded, error IBI during the frame")
                    continue
                crc_txt = "n/a" if crc_ok is None else ("OK" if crc_ok else "MISMATCH")
                print(f"frame {f}: {len(buf)} B in {elapsed * 1e3:.1f} ms "
                      f"({len(buf) * 8 / elapsed / 1e6:.2f} Mbit/s), CRC {crc_txt}, "
                      f"IBI->read {resp_us:.0f} us (host side"
                      + (f", sensor requirement {T_RESP_US} us)" if T_RESP_US else ")"))
                frame = Frame(f, lines, crc_ok, elapsed, resp_us,
                              PIXELS_PER_LINE, LINES_PER_FRAME, BITS_PER_PIXEL)
                frames.append(frame)
                if SAVE_TO_DISK:
                    save_frame(frame)
                if on_frame is not None:
                    r = on_frame(frame)
                    if inspect.isawaitable(r):
                        await r
        finally:
            if DISABLE_AOSC_ON_EXIT:
                await cci_write(REG_AOSC_CONTROL, (0).to_bytes(CTRL_REG_BYTES, CCI_BYTE_ORDER))
        return frames


async def run() -> int:
    frames = await capture()
    good = sum(fr.crc_ok is not False for fr in frames)
    print(f"{good}/{FRAMES} frames captured without CRC error" + (f" -> {OUTPUT_DIR}/" if SAVE_TO_DISK else ""))
    return 0 if good == FRAMES else 1


def describe_ibi(payload: bytes) -> str:
    if len(payload) >= 2 and payload[0] == MDB_OTM:
        return ibi_names().get(payload[1], "other AOSC event")
    return "not an AOSC OTM IBI"


def save_frame(frame: Frame) -> None:
    (OUTPUT_DIR / f"frame_{frame.index:03d}.bin").write_bytes(frame.pixels)
    if frame.bpp == 8:
        header = f"P5 {frame.width} {frame.height} 255\n".encode()
        (OUTPUT_DIR / f"frame_{frame.index:03d}.pgm").write_bytes(header + frame.pixels)


# Synthetic values for the offline checks only. They are NOT the CSI-2 values:
# the CRC is CRC-16/ARC, and the layout constants are arbitrary.
SYNTHETIC = dict(LP_ALIGN=4, ISPB_FILL=b"\x3c\x3c", ISPB_END=b"\xc3\xc3", CRC_BITS=16,
                 CRC_POLY=0xA001, CRC_INIT=0x0000, CRC_REFLECTED=True, CRC_BYTE_ORDER="little")


def selftest() -> None:
    saved = {k: globals()[k] for k in SYNTHETIC}
    globals().update(SYNTHETIC)
    try:
        assert crc(b"123456789") == 0xBB3D                      # CRC-16/ARC check value
        # Synthetic 3-line frame: padded LPs, varying ISPB, CRC at the end.
        px = [bytes([i] * 5) for i in (1, 2, 3)]
        pad = bytes(-5 % LP_ALIGN)
        ispb = [ISPB_FILL * 2 + ISPB_END, ISPB_END]
        body = px[0] + pad + ispb[0] + px[1] + pad + ispb[1] + px[2] + pad
        frame = body + crc(body).to_bytes(2, CRC_BYTE_ORDER)
        for cut in range(len(frame)):
            lines, ok, need = parse_otm(frame[:cut], 5, 3, True, True)
            assert lines is None and 0 < need <= len(frame) - cut, (cut, need)
        lines, ok, need = parse_otm(frame, 5, 3, True, True)
        assert lines == px and ok is True and need == 0
        bad = frame[:-1] + bytes([frame[-1] ^ 1])
        assert parse_otm(bad, 5, 3, True, True)[1] is False
        assert parse_otm(b"\x01" * 8, 8, 1, False, False) == ([b"\x01" * 8], None, 0)
        fr = Frame(0, px, True, 0.0, 0.0, 5, 3, 8)
        assert fr.pixels == b"".join(px) and len(fr.pixels) == 15
    finally:
        globals().update(saved)
    print("selftest OK")


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        selftest()
    else:
        sys.exit(asyncio.run(run()))
