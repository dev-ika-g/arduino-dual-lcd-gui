"""Software stand-in for an LCD Arduino running protocol v5.

Used when the GUI port is "SIM:SPI1" or "SIM:SPI2". It parses the same
packets as the firmware, keeps a 480x320 grayscale framebuffer
(`board.screen`) and replies like the real board.
"""
from __future__ import annotations

import queue
import time

import numpy as np

W, H, IMG = 320, 480, 28
PACKET_LEN = {b"MN": 2 + 7 + 784, b"IM": 2 + 9 + 784, b"IS": 2 + 10 + 784, b"FL": 2 + 3,
              b"ST": 2 + 9, b"CK": 2 + 6}


class SimulatedBoard:
    def __init__(self, name: str, draw_delay: float = 0.05):
        self.name = name.upper()
        self.draw_delay = draw_delay
        self.screen = np.zeros((H, W), np.uint8)
        self.frame_id = 0
        self.bg = 0
        self.old = None            # (x, y, side) of the previous image
        self._rx = bytearray()
        self._out: "queue.Queue[str]" = queue.Queue()
        self._out.put("ARDUINO_READY")

    # pyserial-like interface ------------------------------------------
    def write(self, data: bytes) -> int:
        self._rx += data
        self._parse()
        return len(data)

    def flush(self) -> None:
        pass

    def readline(self) -> bytes:
        try:
            return (self._out.get(timeout=0.2) + "\r\n").encode()
        except queue.Empty:
            return b""

    def close(self) -> None:
        pass

    # firmware behaviour -----------------------------------------------
    def _parse(self) -> None:
        buf = self._rx
        while buf:
            c = buf[0:1]
            if c in (b"M", b"I", b"F", b"S", b"C"):
                if len(buf) < 2:
                    return
                header = bytes(buf[:2])
                n = PACKET_LEN.get(header)
                if n is None:
                    del buf[0]
                    continue
                if len(buf) < n:
                    return
                packet = bytes(buf[:n])
                del buf[:n]
                self._packet(header, packet[2:])
            elif c in (b"N", b"P"):
                end = buf.find(b"\n")
                if end < 0:
                    return
                line = bytes(buf[:end]).decode("ascii", "replace").strip()
                del buf[:end + 1]
                self._text(line)
            else:
                del buf[0]

    def _text(self, line: str) -> None:
        if line == "PING":
            self._out.put(f"PONG,{self.name},5")
        elif line.startswith("NEXT,"):
            ok = line[5:].isdigit() and int(line[5:]) == self.frame_id
            self._out.put(f"NEXT_OK,{self.frame_id}" if ok else "ERROR,BAD_NEXT_ID")
        else:
            self._out.put("ERROR,BAD_COMMAND")

    def _packet(self, header: bytes, p: bytes) -> None:
        fid = int.from_bytes(p[0:2], "big")
        time.sleep(self.draw_delay)
        if header == b"FL":
            self.screen[:] = p[2]
            self.bg, self.old = p[2], None
            self.frame_id = fid
            self._out.put(f"DISPLAYED,{fid}")
            return
        if header == b"CK":
            size, on, off = int.from_bytes(p[2:4], "big"), p[4], p[5]
            if size == 0:
                self._out.put(f"ERROR,BAD_CHECKER,{fid}")
                return
            yy, xx = np.indices((H, W))
            self.screen[:] = np.where(((yy // size + xx // size) & 1).astype(bool), off, on)
            self.bg, self.old = off, None
            self.frame_id = fid
            self._out.put(f"DISPLAYED,{fid}")
            return
        if header == b"ST":
            d, w, g, on, off = p[2], int.from_bytes(p[3:5], "big"), int.from_bytes(p[5:7], "big"), p[7], p[8]
            if d > 1 or w + g == 0:
                self._out.put(f"ERROR,BAD_STRIPES,{fid}")
                return
            n = W if d else H
            band = np.where(np.arange(n) % (w + g) < w, on, off).astype(np.uint8)
            self.screen[:] = band[None, :] if d else band[:, None]
            self.bg, self.old = off, None
            self.frame_id = fid
            self._out.put(f"DISPLAYED,{fid}")
            return
        x, y = int.from_bytes(p[2:4], "big"), int.from_bytes(p[4:6], "big")
        if header == b"IS":
            s = int.from_bytes(p[6:8], "big")
            opaque, bg, pix = bool(p[8] & 1), p[9], p[10:]
        elif header == b"IM":
            s, opaque, bg, pix = IMG * p[6], bool(p[7] & 1), p[8], p[9:]
        else:
            s, opaque, bg, pix = IMG * p[6], False, self.bg, p[7:]
        if not (1 <= s and x + s <= W and y + s <= H):
            self._out.put(f"ERROR,BAD_GEOMETRY,{fid}")
            return
        self.bg = bg
        if self.old is not None and not (opaque and self.old == (x, y, s)):
            ox, oy, os_ = self.old
            self.screen[oy:oy + os_, ox:ox + os_] = bg
        img = np.frombuffer(pix, np.uint8).reshape(IMG, IMG)
        # Same pixel edges as the firmware: source pixel i spans i*s//28 .. (i+1)*s//28.
        widths = np.diff(np.arange(IMG + 1) * s // IMG)
        big = np.repeat(np.repeat(img, widths, axis=0), widths, axis=1)
        region = self.screen[y:y + s, x:x + s]
        if opaque:
            region[:] = big
        else:
            region[big != 0] = big[big != 0]
        self.old = (x, y, s)
        self.frame_id = fid
        self._out.put(f"DISPLAYED,{fid}")
