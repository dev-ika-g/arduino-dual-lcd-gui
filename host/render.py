"""Content generators for the LCDs. Every image is a 28x28 uint8 array.

A `Content` is either an "image" (28x28 array, sent with the IM packet)
or a "solid" (one gray level for the whole screen, sent with FL).
"""
from __future__ import annotations

import hashlib
import os
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

IMG = 28
_RS = getattr(Image, "Resampling", Image)   # Pillow >= 9.1 has Image.Resampling


# ------------------------------ Content ------------------------------
class Content:
    def __init__(self, kind: str, label: str, array=None, gray: int = 0):
        self.kind = kind
        self.label = label
        self.gray = int(gray)
        if kind == "image":
            arr = np.ascontiguousarray(np.clip(array, 0, 255), dtype=np.uint8)
            if arr.shape != (IMG, IMG):
                raise ValueError(f"expected 28x28, got {arr.shape}")
            self.array = arr
            self.key = hashlib.md5(arr.tobytes()).hexdigest()
        elif kind == "solid":
            self.array = None
            self.key = f"solid{self.gray}"
        elif kind in ("stripes", "checker"):
            self.array = None
            self.key = None                  # set by Content.stripes() / checker()
        else:
            raise ValueError(kind)

    @classmethod
    def image(cls, array, label):
        return cls("image", label, array=array)

    @classmethod
    def solid(cls, gray, label=None):
        g = int(gray)
        name = {0: "black", 255: "white"}.get(g, f"gray {g}")
        return cls("solid", label or f"Solid {name}", gray=g)

    @classmethod
    def stripes(cls, vertical: bool, width: int, gap: int, on: int = 255, off: int = 0):
        """Whole-screen stripes: `width` px of gray `on`, then `gap` px of gray `off`."""
        width, gap = int(width), int(gap)
        if width < 0 or gap < 0 or width + gap == 0:
            raise ValueError("stripe width + gap must be at least 1 px")
        size = f"{width} px" if gap == width else f"{width} px / gap {gap} px"
        c = cls("stripes", f"{'Vertical' if vertical else 'Horizontal'} stripes {size}")
        c.vertical, c.width, c.gap, c.on, c.off = bool(vertical), width, gap, int(on), int(off)
        c.key = ("stripes", c.vertical, width, gap, c.on, c.off)
        return c

    @classmethod
    def checker(cls, size: int, on: int = 255, off: int = 0):
        """Whole-screen checkerboard of size x size px squares, `on` at the top-left."""
        size = int(size)
        if size < 1:
            raise ValueError("checker square size must be at least 1 px")
        c = cls("checker", f"Checkerboard {size} px")
        c.size, c.on, c.off = size, int(on), int(off)
        c.key = ("checker", size, c.on, c.off)
        return c

    def screen_array(self, w: int = 320, h: int = 480) -> np.ndarray:
        """The full h x w screen this content produces (stripes / checker only)."""
        if self.kind == "checker":
            yy, xx = np.indices((h, w))
            odd = ((yy // self.size + xx // self.size) & 1).astype(bool)
            return np.where(odd, self.off, self.on).astype(np.uint8)
        n = w if self.vertical else h
        band = np.where(np.arange(n) % (self.width + self.gap) < self.width, self.on, self.off)
        band = band.astype(np.uint8)
        return np.tile(band, (h, 1)) if self.vertical else np.tile(band[:, None], (1, w))

    def inverted(self) -> "Content":
        if self.kind == "solid":
            return Content.solid(255 - self.gray)
        if self.kind == "stripes":
            return Content.stripes(self.vertical, self.width, self.gap, self.off, self.on)
        if self.kind == "checker":
            return Content.checker(self.size, self.off, self.on)
        return Content.image(255 - self.array, self.label + " (inverted)")


# ------------------------------- MNIST -------------------------------
MNIST_URL = "https://storage.googleapis.com/tensorflow/tf-keras-datasets/mnist.npz"
DATA_DIR = Path(__file__).resolve().parent / "data"
_MNIST_PATHS = [DATA_DIR / "mnist.npz", Path.home() / ".keras" / "datasets" / "mnist.npz"]
_mnist = None


def mnist_loaded() -> bool:
    return _mnist is not None


def load_mnist():
    """Return (x_test, y_test). Uses the Keras cache or downloads ~11 MB once."""
    global _mnist
    if _mnist is not None:
        return _mnist
    path = next((p for p in _MNIST_PATHS if p.exists()), None)
    if path is None:
        DATA_DIR.mkdir(exist_ok=True)
        path = DATA_DIR / "mnist.npz"
        tmp = path.with_suffix(".part")
        try:
            urllib.request.urlretrieve(MNIST_URL, tmp)
        except Exception as exc:
            raise RuntimeError(f"Could not download MNIST ({exc}). Download {MNIST_URL} "
                               f"manually and save it as {path}") from exc
        os.replace(tmp, path)
    with np.load(path) as data:
        _mnist = (data["x_test"], data["y_test"])
    return _mnist


def mnist_digit(digit: int, sample: int) -> np.ndarray:
    x_test, y_test = load_mnist()
    idx = np.flatnonzero(y_test == digit)
    if not 0 <= sample < len(idx):
        raise ValueError(f"digit {digit} has samples 0..{len(idx) - 1}")
    return x_test[idx[sample]]


# ------------------------------- fonts -------------------------------
PILLOW_DEFAULT = "Pillow default"
_FONT_DIRS = ["/System/Library/Fonts", "/System/Library/Fonts/Supplemental",
              "/Library/Fonts", "~/Library/Fonts", "C:/Windows/Fonts",
              "/usr/share/fonts", "~/.fonts"]
_SKIP = ("emoji", "lastresort", "symbol", "webdings", "wingdings", "dingbat",
         "ornament", "keyboard", "apple braille")
_fonts = None


def available_fonts() -> dict:
    """Map of font name -> file path ("" = Pillow's built-in font)."""
    global _fonts
    if _fonts is None:
        found = {}
        for d in _FONT_DIRS:
            root = Path(d).expanduser()
            if not root.is_dir():
                continue
            pattern = "**/*" if root.as_posix().startswith("/usr/share") else "*"
            for f in root.glob(pattern):
                if f.suffix.lower() in (".ttf", ".otf", ".ttc") and \
                        not any(s in f.stem.lower() for s in _SKIP):
                    found.setdefault(f.stem, str(f))
        _fonts = {PILLOW_DEFAULT: ""}
        _fonts.update(dict(sorted(found.items(), key=lambda kv: kv[0].lower())))
    return _fonts


def default_font_name() -> str:
    fonts = available_fonts()
    for name in ("Arial", "Helvetica", "DejaVuSans", "Verdana", "Arial Unicode"):
        if name in fonts:
            return name
    return PILLOW_DEFAULT


def font_digit(digit: int, font_name: str, bold: int = 0, mnist_style: bool = True) -> np.ndarray:
    """Render a digit as a 28x28 white-on-black image.

    mnist_style: fit in a 20x20 box and centre by centre of mass, the way MNIST
    digits were prepared. Otherwise fit in 24x24 and centre the bounding box.
    """
    if not 0 <= digit <= 9:
        raise ValueError("digit must be 0..9")
    size = 160
    path = available_fonts().get(font_name, "")
    if path:
        font = ImageFont.truetype(path, size)
    else:
        try:
            font = ImageFont.load_default(size=size)     # Pillow >= 10.1
        except TypeError:
            font = ImageFont.load_default()               # tiny bitmap font
    canvas = Image.new("L", (size * 2, size * 2), 0)
    ImageDraw.Draw(canvas).text((size // 2, size // 4), str(digit), fill=255, font=font,
                                stroke_width=int(bold) * size // 40, stroke_fill=255)
    box = canvas.getbbox()
    if box is None:
        raise ValueError(f"font '{font_name}' has no glyph for {digit}")
    glyph = canvas.crop(box)
    target = 20 if mnist_style else 24
    w, h = glyph.size
    f = target / max(w, h)
    nw, nh = max(1, round(w * f)), max(1, round(h * f))
    g = np.asarray(glyph.resize((nw, nh), _RS.LANCZOS), dtype=float).clip(0, 255)
    if mnist_style and g.sum() > 0:
        ys, xs = np.indices(g.shape)
        cy, cx = (ys * g).sum() / g.sum(), (xs * g).sum() / g.sum()
        top, left = int(round(14 - cy)), int(round(14 - cx))
    else:
        top, left = (IMG - nh) // 2, (IMG - nw) // 2
    top, left = min(max(top, 0), IMG - nh), min(max(left, 0), IMG - nw)
    out = np.zeros((IMG, IMG))
    out[top:top + nh, left:left + nw] = g
    return out.astype(np.uint8)


# ------------------------------ filters ------------------------------
def _radius_grid(cx, cy):
    yy, xx = np.indices((IMG, IMG))
    return np.hypot(xx - cx, yy - cy)


def pinhole(radius: float, cx: float = 13.5, cy: float = 13.5) -> np.ndarray:
    if not 0 < radius <= 20:
        raise ValueError("radius must be in (0, 20]")
    return np.where(_radius_grid(cx, cy) <= radius, 255, 0).astype(np.uint8)


def ring(r_in: float, r_out: float, cx: float = 13.5, cy: float = 13.5) -> np.ndarray:
    if not 0 <= r_in < r_out:
        raise ValueError("need 0 <= inner radius < outer radius")
    r = _radius_grid(cx, cy)
    return np.where((r >= r_in) & (r <= r_out), 255, 0).astype(np.uint8)


# ------------------------------- files -------------------------------
_file_cache = {}


def load_file(path: str):
    """Load a PNG/JPG/... or .npy into a 28x28 uint8 array.

    Returns (array, note) where note says what conversion was applied.
    """
    p = Path(path)
    key = (str(p), p.stat().st_mtime)
    if key in _file_cache:
        return _file_cache[key]
    notes = []
    if p.suffix.lower() == ".npy":
        a = np.load(p, allow_pickle=False)
        if np.iscomplexobj(a):
            a = np.abs(a)
            notes.append("complex -> magnitude")
        a = np.squeeze(a)
        if a.ndim == 3 and a.shape[-1] in (3, 4):
            a = a[..., :3].mean(axis=-1)
        if a.ndim != 2:
            raise ValueError(f"expected a 2-D array, got shape {a.shape}")
        if a.dtype != np.uint8:
            a = a.astype(float)
            finite = a[np.isfinite(a)]
            lo, hi = (finite.min(), finite.max()) if finite.size else (0.0, 0.0)
            a = np.nan_to_num(a, nan=lo, posinf=hi, neginf=lo)
            a = (a - lo) / (hi - lo) * 255 if hi > lo else np.full_like(a, 255 if lo > 0 else 0)
            notes.append(f"scaled {lo:.4g}..{hi:.4g} -> 0..255")
        img = Image.fromarray(np.clip(a, 0, 255).astype(np.uint8))
    else:
        img = Image.open(p).convert("L")
    if img.size != (IMG, IMG):
        w, h = img.size
        method = _RS.BOX if (w >= IMG and h >= IMG) else _RS.NEAREST
        img = img.resize((IMG, IMG), method)
        notes.append(f"resized {h}x{w} -> 28x28")
    result = (np.asarray(img, dtype=np.uint8), "; ".join(notes))
    _file_cache[key] = result
    return result
