"""Serial protocol v3-v5 for the LCD firmware (spi_lcd1_image / spi_lcd2_fourier).

Usable on its own from scripts:

    from lcd_protocol import LcdLink
    with LcdLink("/dev/cu.usbmodem1101") as lcd:   # waits for ARDUINO_READY
        print(lcd.board)                            # "SPI1" or "SPI2" (or "HUGA")
        lcd.fill(255)                               # whole screen white
        lcd.show_image(img28x28, x=104, y=184, scale=3.5, bg_gray=255)
        lcd.stripes(vertical=True, width=4, gap=4)  # whole-screen stripes (firmware v4)
        lcd.checker(size=4)                         # whole-screen checkerboard (firmware v5)

Port names "SIM:SPI1" / "SIM:SPI2" open a software simulator instead of a
real board (see lcd_sim.py), so the GUI can be tried without hardware.
"""
from __future__ import annotations

import threading
import time

import numpy as np

BAUD = 115200
PROTOCOL_VERSION = 3            # oldest firmware the GUI accepts
STRIPES_VERSION = 4             # firmware needed for the ST (stripes) packet
CHECKER_VERSION = 5             # firmware needed for the CK (checkerboard) packet
LCD_W, LCD_H = 320, 480
IMG = 28
FLAG_OPAQUE = 0x01
SIM_PORTS = ["SIM:SPI1", "SIM:SPI2"]


class LcdError(RuntimeError):
    pass


# ----------------------------- packets -------------------------------
def shrink_image(image, side: int) -> np.ndarray:
    """Area-average a 28x28 image down to side x side (side < 28) for scales below 1.

    Averaging keeps the light that falls in each LCD pixel (as a gray level)
    instead of dropping whole source pixels.
    """
    from PIL import Image
    arr = np.clip(np.asarray(image), 0, 255).astype(np.uint8)
    resample = getattr(Image, "Resampling", Image).BOX
    return np.asarray(Image.fromarray(arr).resize((side, side), resample), dtype=np.uint8)


def side_for(scale: float) -> int:
    """On-screen size in LCD pixels of a 28x28 image drawn at `scale` (may be fractional)."""
    return max(1, int(round(IMG * scale)))


def check_geometry(x: int, y: int, side: int) -> None:
    if side < 1:
        raise LcdError(f"image size must be at least 1 px (got {side})")
    if x < 0 or y < 0 or x + side > LCD_W or y + side > LCD_H:
        raise LcdError(f"{side}px image at ({x},{y}) goes off the {LCD_W}x{LCD_H} screen")


def _pixels(image) -> bytes:
    arr = np.asarray(image)
    if arr.shape != (IMG, IMG):
        raise LcdError(f"expected a 28x28 image, got {arr.shape}")
    return np.clip(arr, 0, 255).astype(np.uint8).tobytes()


def _u16(v: int) -> bytes:
    return int(v).to_bytes(2, "big")


def build_mn(frame_id, image, x, y, scale) -> bytes:
    """Original v1 packet: zero pixels are not drawn. Whole-number scale only."""
    check_geometry(x, y, IMG * scale)
    return b"MN" + _u16(frame_id) + _u16(x) + _u16(y) + bytes([scale]) + _pixels(image)


def build_im(frame_id, image, x, y, scale, opaque=True, bg_gray=0) -> bytes:
    """v2 packet, whole-number scale only."""
    check_geometry(x, y, IMG * scale)
    flags = FLAG_OPAQUE if opaque else 0
    return (b"IM" + _u16(frame_id) + _u16(x) + _u16(y)
            + bytes([scale, flags, int(bg_gray) & 0xFF]) + _pixels(image))


def build_is(frame_id, image, x, y, side, opaque=True, bg_gray=0) -> bytes:
    """v3 packet: draw the 28x28 image as side x side LCD pixels (any size)."""
    check_geometry(x, y, side)
    flags = FLAG_OPAQUE if opaque else 0
    return (b"IS" + _u16(frame_id) + _u16(x) + _u16(y) + _u16(side)
            + bytes([flags, int(bg_gray) & 0xFF]) + _pixels(image))


def build_st(frame_id, vertical, width, gap, on=255, off=0) -> bytes:
    """v4 packet: whole-screen stripes, `width` px of `on` then `gap` px of `off`."""
    width, gap = int(width), int(gap)
    if width < 0 or gap < 0 or width + gap == 0 or max(width, gap) > 0xFFFF:
        raise LcdError(f"bad stripes: width {width}, gap {gap}")
    return (b"ST" + _u16(frame_id) + bytes([1 if vertical else 0]) + _u16(width) + _u16(gap)
            + bytes([int(on) & 0xFF, int(off) & 0xFF]))


def build_ck(frame_id, size, on=255, off=0) -> bytes:
    """v5 packet: whole-screen checkerboard of size x size px squares."""
    size = int(size)
    if not 1 <= size <= 0xFFFF:
        raise LcdError(f"bad checker square size: {size}")
    return b"CK" + _u16(frame_id) + _u16(size) + bytes([int(on) & 0xFF, int(off) & 0xFF])


def build_fl(frame_id, gray) -> bytes:
    return b"FL" + _u16(frame_id) + bytes([int(gray) & 0xFF])


# ------------------------------ ports --------------------------------
def pyserial_available() -> bool:
    try:
        import serial  # noqa: F401
        return True
    except ImportError:
        return False


def serial_ports():
    """All serial ports pyserial can see (empty if pyserial is missing)."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return sorted(list_ports.comports(), key=lambda p: p.device)


def candidate_ports() -> list[str]:
    """USB serial ports (Arduinos, CH340 clones...). Skips Bluetooth etc."""
    return [p.device for p in serial_ports() if p.vid is not None]


# ------------------------------ link ---------------------------------
class LcdLink:
    """One connection to one LCD Arduino. Methods block until the board replies."""

    def __init__(self, port: str, baud: int = BAUD, log=None):
        self.port = port
        self.baud = baud
        self.log = log or (lambda msg: None)
        self.ser = None
        self.board: str | None = None
        self.version: int | None = None
        self._frame = 0

    # context manager -------------------------------------------------
    def __enter__(self):
        return self.open()

    def __exit__(self, *exc):
        self.close()

    def open(self, ready_timeout: float = 20.0) -> "LcdLink":
        if self.port.upper().startswith("SIM:"):
            from lcd_sim import SimulatedBoard
            self.ser = SimulatedBoard(self.port[4:])
        else:
            try:
                import serial
            except ImportError as exc:
                raise LcdError("pyserial is not installed: run  pip install pyserial") from exc
            # Opening the port resets the Mega; its setup() then prints ARDUINO_READY.
            self.ser = serial.Serial(self.port, self.baud, timeout=0.2, write_timeout=10)
        try:
            self._wait(lambda l: l == "ARDUINO_READY", ready_timeout,
                       "ARDUINO_READY (is the sketch uploaded? is the Serial Monitor closed?)")
            self.board, self.version = self.ping()
        except Exception:
            self.close()
            raise
        return self

    def close(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    @property
    def is_open(self) -> bool:
        return self.ser is not None

    # commands ---------------------------------------------------------
    def ping(self, timeout: float = 3.0):
        self._write(b"PING\n")
        try:
            line = self._wait(lambda l: l.startswith("PONG,"), timeout, "PONG")
        except LcdError as exc:
            raise LcdError(f"{self.port}: no reply to PING - board is probably running the "
                           f"old v1 sketch; upload firmware/spi_lcd1_image or spi_lcd2_fourier") from exc
        parts = line.split(",")
        board = parts[1] if len(parts) > 1 else "?"
        version = int(parts[2]) if len(parts) > 2 and parts[2].isdigit() else 0
        if version < PROTOCOL_VERSION:
            raise LcdError(f"{self.port}: firmware v{version}, need v{PROTOCOL_VERSION} - "
                           f"re-upload spi_lcd1_image / spi_lcd2_fourier")
        return board, version

    def fill(self, gray: int, timeout: float = 30.0) -> float:
        """Fill the whole screen with one gray level. Returns seconds taken."""
        fid = self._next_id()
        return self._transact(build_fl(fid, gray), fid, timeout)

    def stripes(self, vertical: bool, width: int, gap: int, on: int = 255, off: int = 0,
                timeout: float = 30.0) -> float:
        """Fill the screen with stripes. Returns seconds taken."""
        if (self.version or 0) < STRIPES_VERSION:
            raise LcdError(f"{self.port}: stripes need firmware v{STRIPES_VERSION} "
                           f"(board has v{self.version}) - re-upload spi_lcd1_image / "
                           f"spi_lcd2_fourier")
        fid = self._next_id()
        return self._transact(build_st(fid, vertical, width, gap, on, off), fid, timeout)

    def checker(self, size: int, on: int = 255, off: int = 0, timeout: float = 30.0) -> float:
        """Fill the screen with a checkerboard. Returns seconds taken."""
        if (self.version or 0) < CHECKER_VERSION:
            raise LcdError(f"{self.port}: checkerboard needs firmware v{CHECKER_VERSION} "
                           f"(board has v{self.version}) - re-upload spi_lcd1_image / "
                           f"spi_lcd2_fourier")
        fid = self._next_id()
        return self._transact(build_ck(fid, size, on, off), fid, timeout)

    def show_image(self, image, x, y, scale, opaque=True, bg_gray=0, timeout=30.0) -> float:
        """Draw a 28x28 image at any scale (e.g. 3.5 or 0.5). Returns seconds taken.

        Below scale 1 the image is shrunk here (area average) and sent at 1 px per
        pixel inside a 28x28 block padded with the background (or with zeros,
        which aren't drawn, when not opaque).
        """
        side = side_for(scale)
        if side < IMG:
            check_geometry(x, y, side)
            small = shrink_image(image, side)
            bx, by = min(x, LCD_W - IMG), min(y, LCD_H - IMG)   # keep the block on screen
            block = np.full((IMG, IMG), bg_gray if opaque else 0, np.uint8)
            block[y - by:y - by + side, x - bx:x - bx + side] = small
            image, x, y, side = block, bx, by, IMG
        fid = self._next_id()
        packet = build_is(fid, image, x, y, side, opaque, bg_gray)
        return self._transact(packet, fid, timeout)

    # internals --------------------------------------------------------
    def _next_id(self) -> int:
        self._frame = self._frame % 65535 + 1
        return self._frame

    def _write(self, data: bytes) -> None:
        if self.ser is None:
            raise LcdError(f"{self.port}: not open")
        self.ser.write(data)
        self.ser.flush()

    def _transact(self, packet: bytes, fid: int, timeout: float) -> float:
        t0 = time.monotonic()
        self._write(packet)
        self._wait(lambda l: l == f"DISPLAYED,{fid}", timeout, f"DISPLAYED,{fid}",
                   fail=lambda l: l.startswith("ERROR,") and l.endswith(f",{fid}"))
        return time.monotonic() - t0

    def _wait(self, ok, timeout, what, fail=None) -> str:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.ser is None:
                raise LcdError(f"{self.port}: closed")
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", errors="replace").strip()
            if not line:
                continue
            if ok(line):
                return line
            if fail is not None and fail(line):
                raise LcdError(f"{self.port}: {line}")
            self.log(f"<- {line}")
        raise LcdError(f"{self.port}: timed out waiting for {what}")


def probe_ports(ports, log=None, ready_timeout: float = 15.0) -> list[LcdLink]:
    """Open every port in parallel and return the ones that answer as v2 boards.

    The returned links are left open (opening resets the board, so we keep them).
    """
    log = log or (lambda msg: None)
    found, lock = [], threading.Lock()

    def probe(port):
        link = LcdLink(port)
        try:
            link.open(ready_timeout=ready_timeout)
        except Exception as exc:
            log(f"{port}: {exc}")
            return
        log(f"{port}: found {link.board} v{link.version}")
        with lock:
            found.append(link)

    threads = [threading.Thread(target=probe, args=(p,), daemon=True) for p in ports]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    return found
