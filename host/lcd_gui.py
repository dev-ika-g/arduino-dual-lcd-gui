#!/usr/bin/env python3
"""Dual-LCD control GUI (two SPI LCDs, one Arduino Mega each).

Build an IMAGE and a FILTER, choose which LCD each one is shown on, position
them, and send. Run from a terminal (not inside Spyder):

    cd host
    python lcd_gui.py

Pick "SIM:SPI1" / "SIM:SPI2" as ports to try it without hardware.
"""
from __future__ import annotations

import queue
import threading
import time
import tkinter as tk
from collections import namedtuple
from tkinter import filedialog, ttk

import numpy as np
from PIL import Image, ImageTk

import render
from lcd_protocol import (IMG, LCD_H, LCD_W, SIM_PORTS, LcdError, LcdLink, candidate_ports,
                          probe_ports, pyserial_available, serial_ports, shrink_image,
                          side_for)

PV = 0.75                      # preview pixels per LCD pixel
SCREENS = ("LCD1", "LCD2")
EXPECTED_BOARD = {"LCD1": "SPI1", "LCD2": "SPI2"}   # name each firmware reports
PLANE = {"LCD1": "Image plane", "LCD2": "Fourier plane"}   # role of each LCD in the 4f setup
ASSIGN_CHOICES = ("LCD1", "LCD2", "None")
SOURCE_MODES = ("MNIST digit", "Font digit", "Pinhole", "Ring", "Solid", "Stripes",
                "Checkerboard", "File")
PATTERNS = ("stripes", "checker")       # whole-screen patterns the board draws itself
AUTO_SEND_DELAY_MS = 300
SCALE_MIN = 0.04                                  # 28 x 0.04 = 1 LCD pixel; below 1 the
                                                  # image is area-averaged down on the laptop
SCALE_MAX = int(min(LCD_W, LCD_H) / IMG * 100) / 100   # largest that fits the 320 px width (11.42)
OK_COLOR, WARN_COLOR, ERR_COLOR, DIM_COLOR = "#1a7f37", "#b35900", "#c62828", "#777777"

Geometry = namedtuple("Geometry", "x y scale side bg opaque")   # side = on-screen px


def gray_hex(g: int) -> str:
    return f"#{g:02x}{g:02x}{g:02x}"


def parse_int(var, default=0) -> int:
    try:
        return int(float(var.get()))
    except (tk.TclError, ValueError):
        return default


def parse_float(var, default=0.0) -> float:
    try:
        return float(var.get())
    except (tk.TclError, ValueError):
        return default


class NotReady(Exception):
    """Content can't be built yet (e.g. MNIST still loading)."""


# =========================== board worker ============================
class BoardWorker:
    """Runs blocking serial jobs for one LCD on a background thread."""

    def __init__(self, app: "App", screen: str):
        self.app = app
        self.screen = screen
        self.link: LcdLink | None = None
        self.pending = 0            # jobs queued or running (UI thread only)
        self._jobs: "queue.Queue" = queue.Queue()
        threading.Thread(target=self._loop, daemon=True).start()

    def submit(self, fn, on_done=None) -> None:
        self.pending += 1
        self._jobs.put((fn, on_done))

    def _loop(self) -> None:
        while True:
            fn, on_done = self._jobs.get()
            try:
                result, error = fn(), None
            except Exception as exc:          # reported in the log
                result, error = None, exc
            self.app.post(self._finish, on_done, result, error)

    def _finish(self, on_done, result, error) -> None:
        self.pending -= 1
        if on_done is not None:
            on_done(result, error)
        self.app.job_finished(self.screen)


# =========================== source panel ============================
class SourcePanel(ttk.LabelFrame):
    """Builds one piece of content (the IMAGE or the FILTER)."""

    def __init__(self, master, app: "App", title: str, mode: str, assign: str):
        super().__init__(master, text=title, padding=8)
        self.app = app
        self.title = title
        self._content = None
        self._dirty = True
        self._photo = None

        self.mode = tk.StringVar(value=mode)
        self.assign = tk.StringVar(value=assign)
        self._last_assign = assign
        self.invert = tk.BooleanVar(value=False)
        # per-mode settings
        self.digit = tk.StringVar(value="7")
        self.sample = tk.StringVar(value="0")
        self.font_digit = tk.StringVar(value="7")
        self.font_name = tk.StringVar(value=render.default_font_name())
        self.bold = tk.StringVar(value="0")
        self.mnist_style = tk.BooleanVar(value=True)
        self.radius = tk.StringVar(value="4")
        self.r_in = tk.StringVar(value="3")
        self.r_out = tk.StringVar(value="7")
        self.cx = tk.StringVar(value="13.5")
        self.cy = tk.StringVar(value="13.5")
        self.solid = tk.StringVar(value="black")
        self.solid_gray = tk.IntVar(value=128)
        self.file_path = tk.StringVar(value="")
        self.stripe_dir = tk.StringVar(value="vertical")
        self.stripe_width = tk.StringVar(value="10")
        self.checker_size = tk.StringVar(value="10")

        self._build_ui()
        for var in (self.invert, self.digit, self.sample, self.font_digit, self.font_name,
                    self.bold, self.mnist_style, self.radius, self.r_in, self.r_out,
                    self.cx, self.cy, self.solid, self.solid_gray, self.file_path,
                    self.stripe_dir, self.stripe_width, self.checker_size):
            var.trace_add("write", lambda *_: self.changed())
        self.mode.trace_add("write", lambda *_: self._mode_changed())
        self.assign.trace_add("write", lambda *_: self._assign_changed())
        self._show_mode_frame()

    # ---- UI ----------------------------------------------------------
    def _build_ui(self) -> None:
        top = ttk.Frame(self)
        top.grid(row=0, column=0, columnspan=2, sticky="ew")
        ttk.Label(top, text="Source").pack(side="left")
        ttk.Combobox(top, textvariable=self.mode, values=SOURCE_MODES, state="readonly",
                     width=12).pack(side="left", padx=(4, 12))
        ttk.Label(top, text="Show on").pack(side="left")
        ttk.Combobox(top, textvariable=self.assign, values=ASSIGN_CHOICES, state="readonly",
                     width=6).pack(side="left", padx=4)

        self.options = ttk.Frame(self)
        self.options.grid(row=1, column=0, sticky="nw", pady=(8, 0))
        self.thumb = tk.Label(self, width=112, height=112, bg="#222", relief="sunken", bd=1)
        self.thumb.grid(row=1, column=1, rowspan=2, sticky="ne", padx=(10, 0), pady=(8, 0))
        ttk.Checkbutton(self, text="Invert", variable=self.invert).grid(
            row=2, column=0, sticky="sw")
        self.status = ttk.Label(self, text="", wraplength=300, foreground=DIM_COLOR)
        self.status.grid(row=3, column=0, columnspan=2, sticky="w", pady=(6, 0))
        self.columnconfigure(0, weight=1)

        self.frames = {m: ttk.Frame(self.options) for m in SOURCE_MODES}

        f = self.frames["MNIST digit"]
        self._spin(f, "Digit", self.digit, 0, 9, 1, 0)
        self._spin(f, "Sample #", self.sample, 0, 1134, 1, 1)

        f = self.frames["Font digit"]
        self._spin(f, "Digit", self.font_digit, 0, 9, 1, 0)
        ttk.Label(f, text="Font").grid(row=1, column=0, sticky="w")
        ttk.Combobox(f, textvariable=self.font_name, values=list(render.available_fonts()),
                     state="readonly", width=18).grid(row=1, column=1, sticky="w", pady=1)
        self._spin(f, "Bold", self.bold, 0, 5, 1, 2)
        ttk.Checkbutton(f, text="MNIST-style (20px box, centre of mass)",
                        variable=self.mnist_style).grid(row=3, column=0, columnspan=2, sticky="w")

        f = self.frames["Pinhole"]
        self._spin(f, "Radius", self.radius, 0.5, 20, 0.5, 0)
        self._spin(f, "Centre x", self.cx, 0, 27, 0.5, 1)
        self._spin(f, "Centre y", self.cy, 0, 27, 0.5, 2)

        f = self.frames["Ring"]
        self._spin(f, "Inner r", self.r_in, 0, 20, 0.5, 0)
        self._spin(f, "Outer r", self.r_out, 0.5, 20, 0.5, 1)
        self._spin(f, "Centre x", self.cx, 0, 27, 0.5, 2)
        self._spin(f, "Centre y", self.cy, 0, 27, 0.5, 3)

        f = self.frames["Solid"]
        for i, (txt, val) in enumerate((("Black", "black"), ("White", "white"),
                                        ("Gray level", "gray"))):
            ttk.Radiobutton(f, text=txt, value=val, variable=self.solid).grid(
                row=i, column=0, sticky="w")
        ttk.Scale(f, from_=0, to=255, variable=self.solid_gray, length=110,
                  command=lambda v: self.solid_gray.set(int(float(v)))).grid(
            row=2, column=1, sticky="w")
        ttk.Label(f, textvariable=self.solid_gray, width=4).grid(row=2, column=2, sticky="w")
        ttk.Label(f, text="Fills the whole LCD", foreground=DIM_COLOR).grid(
            row=3, column=0, columnspan=3, sticky="w")

        f = self.frames["Stripes"]
        ttk.Radiobutton(f, text="Vertical", value="vertical", variable=self.stripe_dir).grid(
            row=0, column=0, sticky="w")
        ttk.Radiobutton(f, text="Horizontal", value="horizontal",
                        variable=self.stripe_dir).grid(row=0, column=1, sticky="w")
        self._spin(f, "Stripe width (px)", self.stripe_width, 1, LCD_H, 1, 1)
        ttk.Label(f, text="Equal white and black stripes, in LCD pixels;\nfills the whole LCD "
                          "(Invert swaps the colours)", foreground=DIM_COLOR).grid(
            row=2, column=0, columnspan=2, sticky="w")

        f = self.frames["Checkerboard"]
        self._spin(f, "Square size (px)", self.checker_size, 1, LCD_H, 1, 0)
        ttk.Label(f, text="White and black squares, in LCD pixels;\nfills the whole LCD "
                          "(Invert swaps the colours)", foreground=DIM_COLOR).grid(
            row=1, column=0, columnspan=2, sticky="w")

        f = self.frames["File"]
        ttk.Entry(f, textvariable=self.file_path, width=22, state="readonly").grid(
            row=0, column=0, sticky="w")
        ttk.Button(f, text="Browse…", command=self._browse).grid(row=0, column=1, padx=4)
        ttk.Label(f, text=".png/.jpg (grayscale) or .npy array;\nresized to 28x28 if needed",
                  foreground=DIM_COLOR).grid(row=1, column=0, columnspan=2, sticky="w")

    @staticmethod
    def _spin(frame, label, var, lo, hi, inc, row) -> None:
        ttk.Label(frame, text=label).grid(row=row, column=0, sticky="w")
        ttk.Spinbox(frame, textvariable=var, from_=lo, to=hi, increment=inc, width=7).grid(
            row=row, column=1, sticky="w", pady=1)

    def _browse(self) -> None:
        path = filedialog.askopenfilename(
            title=f"Choose {self.title.lower()} file",
            filetypes=[("Images and arrays", "*.png *.jpg *.jpeg *.bmp *.tif *.tiff *.npy"),
                       ("All files", "*.*")])
        if path:
            self.file_path.set(path)

    def _show_mode_frame(self) -> None:
        for f in self.frames.values():
            f.pack_forget()
        self.frames[self.mode.get()].pack(anchor="nw")

    def _mode_changed(self) -> None:
        self._show_mode_frame()
        if self.mode.get() == "MNIST digit":
            self.app.mnist_error = None           # allow a retry
        self.changed()

    def _assign_changed(self) -> None:
        prev, new = self._last_assign, self.assign.get()
        self._last_assign = new
        self.app.assignment_changed(self, prev, new)

    # ---- content -----------------------------------------------------
    def changed(self) -> None:
        self._dirty = True
        self.app.source_changed(self)

    def content(self):
        """Current Content, or None if it can't be built (status shows why)."""
        if self._dirty:
            self._dirty = False
            try:
                self._content, note = self._build()
                self._set_status(note)
            except NotReady as exc:
                self._content = None
                self._set_status(str(exc))
            except Exception as exc:
                self._content = None
                self._set_status(str(exc), color=ERR_COLOR)
            self._update_thumb()
        return self._content

    def _build(self):
        mode, note = self.mode.get(), ""
        if mode == "MNIST digit":
            if not render.mnist_loaded():
                if self.app.mnist_error:
                    raise RuntimeError(self.app.mnist_error)
                self.app.ensure_mnist()
                raise NotReady("Loading MNIST test set…")
            d, s = parse_int(self.digit), parse_int(self.sample)
            c = render.Content.image(render.mnist_digit(d, s), f"MNIST {d} #{s}")
        elif mode == "Font digit":
            d = parse_int(self.font_digit)
            arr = render.font_digit(d, self.font_name.get(), parse_int(self.bold),
                                    self.mnist_style.get())
            c = render.Content.image(arr, f"Font {d} ({self.font_name.get()})")
        elif mode == "Pinhole":
            r = parse_float(self.radius)
            arr = render.pinhole(r, parse_float(self.cx, 13.5), parse_float(self.cy, 13.5))
            c = render.Content.image(arr, f"Pinhole r={r:g}")
        elif mode == "Ring":
            a, b = parse_float(self.r_in), parse_float(self.r_out)
            arr = render.ring(a, b, parse_float(self.cx, 13.5), parse_float(self.cy, 13.5))
            c = render.Content.image(arr, f"Ring {a:g}-{b:g}")
        elif mode == "Solid":
            g = {"black": 0, "white": 255}.get(self.solid.get(), self.solid_gray.get())
            c = render.Content.solid(g)
        elif mode == "Stripes":
            w = parse_int(self.stripe_width, 0)
            if w < 1:
                raise NotReady("Enter a stripe width (1 px or more)")
            vertical = self.stripe_dir.get() == "vertical"
            c = render.Content.stripes(vertical, w, w)          # gap = width: uniform
            span, axis = (LCD_W, "width") if vertical else (LCD_H, "height")
            note = f"Period {2 * w} px ({span / (2 * w):g} per screen {axis})"
        elif mode == "Checkerboard":
            n = parse_int(self.checker_size, 0)
            if n < 1:
                raise NotReady("Enter a square size (1 px or more)")
            c = render.Content.checker(n)
            note = f"{LCD_W / n:g} x {LCD_H / n:g} squares"
        else:  # File
            path = self.file_path.get()
            if not path:
                raise NotReady("Choose a file…")
            arr, note = render.load_file(path)
            c = render.Content.image(arr, path.replace("\\", "/").rsplit("/", 1)[-1])
        if self.invert.get():
            c = c.inverted()
        return c, note

    def _set_status(self, text, color=DIM_COLOR) -> None:
        self.status.configure(text=text, foreground=color)

    def _update_thumb(self) -> None:
        c = self._content
        if c is None:
            self._photo = None
            self.thumb.configure(image="", text="—", fg="#888")
            return
        if c.kind == "solid":
            img = Image.new("L", (112, 112), c.gray)
        elif c.kind in PATTERNS:                     # top-left 112x112 px of the screen
            img = Image.fromarray(c.screen_array(LCD_W, LCD_H)[:112, :112])
        else:
            img = Image.fromarray(c.array).resize((112, 112), render._RS.NEAREST)
        self._photo = ImageTk.PhotoImage(img)
        self.thumb.configure(image=self._photo, text="")


# =========================== screen panel ============================
class ScreenPanel(ttk.LabelFrame):
    """One physical LCD: connection, preview, position, background, send."""

    CW, CH = int(LCD_W * PV), int(LCD_H * PV)

    def __init__(self, master, app: "App", screen: str):
        super().__init__(master, text=f"{screen} – {PLANE[screen]}  ({EXPECTED_BOARD[screen]})",
                         padding=8)
        self.app = app
        self.screen = screen
        self.lcd_bg = None          # gray currently on the LCD background (None = unknown)
        self.sent_sig = None        # signature of what the LCD currently shows
        self.auto_pending = False
        self._photo = None
        self._drag = None

        self.port = tk.StringVar()
        self.x = tk.StringVar(value="104")
        self.y = tk.StringVar(value="184")
        self.scale = tk.StringVar(value="4")
        self.bg = tk.StringVar(value="black")
        self.transparent = tk.BooleanVar(value=False)
        self.locked = tk.BooleanVar(value=False)
        self.anchor = None          # (cx, cy) in LCD px the image stays centred on, when locked

        self._build_ui()
        for var in (self.x, self.y, self.scale):
            var.trace_add("write", lambda *_: self._position_changed())
        for var in (self.bg, self.transparent):
            var.trace_add("write", lambda *_: self.app.screen_changed(self.screen))

    def _build_ui(self) -> None:
        conn = ttk.Frame(self)
        conn.pack(fill="x")
        self.port_box = ttk.Combobox(conn, textvariable=self.port, width=24)
        self.port_box.pack(side="left")
        self.connect_btn = ttk.Button(conn, text="Connect", width=10,
                                      command=lambda: self.app.toggle_connection(self.screen))
        self.connect_btn.pack(side="left", padx=4)
        self.conn_status = ttk.Label(self, text="● not connected", foreground=DIM_COLOR)
        self.conn_status.pack(anchor="w", pady=(2, 6))

        self.canvas = tk.Canvas(self, width=self.CW, height=self.CH, bg="black",
                                highlightthickness=1, highlightbackground="#888",
                                cursor="fleur")
        self.canvas.pack()
        self.canvas.bind("<ButtonPress-1>", self._on_press)
        self.canvas.bind("<B1-Motion>", self._on_drag)
        self.canvas.bind("<ButtonRelease-1>", lambda e: setattr(self, "_drag", None))
        self.showing = ttk.Label(self, text="", foreground=DIM_COLOR)
        self.showing.pack(anchor="w", pady=(2, 4))

        pos = ttk.Frame(self)
        pos.pack(fill="x")
        self.spins = {}
        for label, var, lo, hi, inc, fmt in (("X", self.x, 0, LCD_W, 1, "%.0f"),
                                             ("Y", self.y, 0, LCD_H, 1, "%.0f"),
                                             ("Scale", self.scale, SCALE_MIN, SCALE_MAX, 0.1,
                                              "%.2f")):
            ttk.Label(pos, text=label).pack(side="left")
            self.spins[label] = ttk.Spinbox(pos, textvariable=var, from_=lo, to=hi,
                                            increment=inc, width=5 if label == "Scale" else 4,
                                            format=fmt)
            self.spins[label].pack(side="left", padx=(2, 6))
        self.center_btn = ttk.Button(pos, text="Centre", width=7, command=self.center)
        self.center_btn.pack(side="left")

        lockf = ttk.Frame(self)
        lockf.pack(fill="x", pady=(4, 0))
        ttk.Checkbutton(lockf, text="Lock centre (beam spot)", variable=self.locked,
                        command=self._lock_toggled).pack(side="left")
        self.lock_label = ttk.Label(lockf, text="", foreground=DIM_COLOR)
        self.lock_label.pack(side="left", padx=6)

        bgf = ttk.Frame(self)
        bgf.pack(fill="x", pady=(4, 0))
        ttk.Label(bgf, text="Background").pack(side="left")
        ttk.Radiobutton(bgf, text="black", value="black", variable=self.bg).pack(side="left")
        ttk.Radiobutton(bgf, text="white", value="white", variable=self.bg).pack(side="left")
        ttk.Checkbutton(self, text="Transparent zeros (0-pixels show background)",
                        variable=self.transparent).pack(anchor="w")

        send = ttk.Frame(self)
        send.pack(fill="x", pady=(6, 0))
        ttk.Button(send, text=f"Send to {self.screen}",
                   command=lambda: self.app.send_screen(self.screen)).pack(side="left")
        self.sync = ttk.Label(send, text="", foreground=DIM_COLOR)
        self.sync.pack(side="left", padx=8)

    # ---- geometry ----------------------------------------------------
    def geometry(self) -> Geometry:
        s = round(min(max(parse_float(self.scale, 1.0), SCALE_MIN), SCALE_MAX), 2)
        side = side_for(s)
        if self.anchor is not None:               # locked: stay centred on the beam spot
            x, y = int(round(self.anchor[0] - side / 2)), int(round(self.anchor[1] - side / 2))
        else:
            x, y = parse_int(self.x), parse_int(self.y)
        x = min(max(x, 0), LCD_W - side)
        y = min(max(y, 0), LCD_H - side)
        bg = 255 if self.bg.get() == "white" else 0
        return Geometry(x, y, s, side, bg, not self.transparent.get())

    def set_position(self, x, y, scale=None) -> None:
        if scale is not None and parse_float(self.scale, None) != scale:
            self.scale.set(f"{scale:g}")
        if str(x) != self.x.get():
            self.x.set(str(x))
        if str(y) != self.y.get():
            self.y.set(str(y))

    def _position_changed(self) -> None:
        # Clamp only complete numbers so typing isn't fought mid-entry.
        try:
            raw = (int(float(self.x.get())), int(float(self.y.get())), float(self.scale.get()))
        except ValueError:
            return
        g = self.geometry()
        # Scale is not rewritten here (that would fight half-typed values);
        # geometry() clamps it and the "Showing" line shows the size actually used.
        if (g.x, g.y) != raw[:2]:
            self.set_position(g.x, g.y)               # re-enters with valid values
            return
        self.app.position_changed(self.screen)

    def _lock_toggled(self) -> None:
        if self.locked.get():
            g = self.geometry()
            self.anchor = (g.x + g.side / 2, g.y + g.side / 2)
            self.app.log(f"{self.screen}: centre locked at "
                         f"({self.anchor[0]:g}, {self.anchor[1]:g}) LCD px")
        else:
            self.anchor = None
            self.app.log(f"{self.screen}: centre unlocked")
        state = "disabled" if self.anchor else "normal"
        for w in (self.spins["X"], self.spins["Y"], self.center_btn):
            w.configure(state=state)
        self.canvas.configure(cursor="arrow" if self.anchor else "fleur")
        self.lock_label.configure(
            text=f"at ({self.anchor[0]:g}, {self.anchor[1]:g})" if self.anchor else "")
        self._position_changed()

    def center(self) -> None:
        if self.anchor is not None:
            return
        side = self.geometry().side
        self.set_position((LCD_W - side) // 2, (LCD_H - side) // 2)

    def _on_press(self, event) -> None:
        if self.anchor is not None:               # locked: no dragging
            self._drag = None
            return
        g = self.geometry()
        side = g.side
        lx, ly = event.x / PV, event.y / PV
        if g.x <= lx < g.x + side and g.y <= ly < g.y + side:
            self._drag = (lx - g.x, ly - g.y)
        else:                                     # click elsewhere: centre image there
            self._drag = (side / 2, side / 2)
            self._move_to(lx, ly)

    def _on_drag(self, event) -> None:
        if self._drag:
            self._move_to(event.x / PV, event.y / PV)

    def _move_to(self, lx, ly) -> None:
        side = self.geometry().side
        x = int(round(min(max(lx - self._drag[0], 0), LCD_W - side)))
        y = int(round(min(max(ly - self._drag[1], 0), LCD_H - side)))
        self.set_position(x, y)

    # ---- drawing -----------------------------------------------------
    def redraw(self, content, source_title) -> None:
        cv = self.canvas
        cv.delete("all")
        g = self.geometry()
        if content is not None and content.kind == "solid":
            cv.configure(bg=gray_hex(content.gray))
            self.showing.configure(text=f"Showing: {source_title} – {content.label}")
            self._draw_anchor()
            return
        if content is not None and content.kind in PATTERNS:
            # Preview is scaled by PV, so very fine patterns may look uneven here.
            full = Image.fromarray(content.screen_array(LCD_W, LCD_H))
            self._photo = ImageTk.PhotoImage(full.resize((self.CW, self.CH), render._RS.BOX))
            cv.create_image(0, 0, image=self._photo, anchor="nw")
            self.showing.configure(text=f"Showing: {source_title} – {content.label}")
            self._draw_anchor()
            return
        cv.configure(bg=gray_hex(g.bg))
        if content is None:
            fg = "#666" if g.bg else "#999"
            cv.create_text(self.CW // 2, self.CH // 2, fill=fg,
                           text="Nothing assigned\n(sending shows the background)",
                           justify="center")
            self.showing.configure(text="Showing: nothing")
            self._draw_anchor()
            return
        arr = content.array
        if g.side < IMG:                          # same area-average the board will get
            arr = shrink_image(arr, g.side)
        if not g.opaque:
            arr = np.where(arr == 0, g.bg, arr).astype(np.uint8)
        side = max(1, int(round(g.side * PV)))
        self._photo = ImageTk.PhotoImage(Image.fromarray(arr).resize((side, side),
                                                                     render._RS.NEAREST))
        px, py = g.x * PV, g.y * PV
        cv.create_image(px, py, image=self._photo, anchor="nw")
        cv.create_rectangle(px - 1, py - 1, px + side, py + side, outline="#2f9bff", dash=(3, 2))
        self.showing.configure(
            text=f"Showing: {source_title} – {content.label}   "
                 f"({g.x},{g.y}) ×{g.scale:g} = {g.side}px")
        self._draw_anchor()

    def _draw_anchor(self) -> None:
        """Mark the locked beam spot with a red crosshair."""
        if self.anchor is None:
            return
        cx, cy, r = self.anchor[0] * PV, self.anchor[1] * PV, 7
        for dash in ((), (2, 2)):                 # solid + dashed so it shows on any gray
            colour = "#ff3b30" if not dash else "#ffffff"
            self.canvas.create_line(cx - r, cy, cx + r, cy, fill=colour, dash=dash)
            self.canvas.create_line(cx, cy - r, cx, cy + r, fill=colour, dash=dash)
        self.canvas.create_oval(cx - 3, cy - 3, cx + 3, cy + 3, outline="#ff3b30")

    def set_conn_status(self, text, color) -> None:
        self.conn_status.configure(text=text, foreground=color)

    def update_sync(self, connected, busy, current_sig) -> None:
        self.connect_btn.configure(text="Disconnect" if connected else "Connect")
        if not connected:
            self.sync.configure(text="", foreground=DIM_COLOR)
        elif busy:
            self.sync.configure(text="sending…", foreground=WARN_COLOR)
        elif self.sent_sig == current_sig:
            self.sync.configure(text="✓ LCD matches preview", foreground=OK_COLOR)
        else:
            self.sync.configure(text="● changes not sent", foreground=WARN_COLOR)


# ================================ app ================================
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Dual LCD Control")
        self._ui_q: "queue.Queue" = queue.Queue()
        self._auto_after = {}
        self._linking = False
        self._swapping = False
        self._detecting = False
        self.mnist_error = None
        self._mnist_loading = False
        self.workers = {s: BoardWorker(self, s) for s in SCREENS}
        self.link_positions = tk.BooleanVar(value=False)
        self.auto_send = tk.BooleanVar(value=False)

        self._build_ui()
        self.refresh_ports(log=True)
        if not pyserial_available():
            self.log("pyserial is not installed – only SIM ports work. "
                     "Install with:  pip install pyserial")
        self.refresh_all()
        self.after(30, self._poll)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ---- layout ------------------------------------------------------
    def _build_ui(self) -> None:
        bar = ttk.Frame(self, padding=(8, 8, 8, 0))
        bar.pack(fill="x")
        ttk.Button(bar, text="Refresh ports", command=lambda: self.refresh_ports(log=True)).pack(
            side="left")
        self.detect_btn = ttk.Button(bar, text="Auto-detect boards", command=self.auto_detect)
        self.detect_btn.pack(
            side="left", padx=6)
        ttk.Label(bar, text="Close the Arduino IDE Serial Monitor before connecting.",
                  foreground=DIM_COLOR).pack(side="left", padx=8)

        main = ttk.Frame(self, padding=8)
        main.pack(fill="both", expand=True)
        left = ttk.Frame(main)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        self.image_src = SourcePanel(left, self, "IMAGE", "MNIST digit", "LCD1")
        self.image_src.pack(fill="x")
        self.filter_src = SourcePanel(left, self, "FILTER", "Pinhole", "LCD2")
        self.filter_src.pack(fill="x", pady=(8, 0))
        self.sources = (self.image_src, self.filter_src)

        self.screens = {}
        for i, s in enumerate(SCREENS, start=1):
            panel = ScreenPanel(main, self, s)
            panel.grid(row=0, column=i, sticky="n", padx=4)
            self.screens[s] = panel

        actions = ttk.Frame(self, padding=(8, 0))
        actions.pack(fill="x")
        ttk.Button(actions, text="⇄ Swap LCDs", command=self.swap).pack(side="left")
        ttk.Checkbutton(actions, text="Link positions", variable=self.link_positions,
                        command=self._link_toggled).pack(side="left", padx=10)
        ttk.Checkbutton(actions, text="Auto-send on change", variable=self.auto_send,
                        command=self._auto_toggled).pack(side="left")
        ttk.Button(actions, text="Blank both", command=self.blank_both).pack(side="right")
        ttk.Button(actions, text="Send BOTH", command=self.send_both).pack(side="right", padx=6)

        logf = ttk.Frame(self, padding=8)
        logf.pack(fill="both", expand=True)
        self.log_text = tk.Text(logf, height=7, wrap="word", state="disabled",
                                font=("Menlo", 11))
        sb = ttk.Scrollbar(logf, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=sb.set)
        self.log_text.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")

    # ---- thread plumbing ---------------------------------------------
    def post(self, fn, *args) -> None:
        """Run fn(*args) on the Tk thread (safe to call from any thread)."""
        self._ui_q.put((fn, args))

    def _poll(self) -> None:
        try:
            while True:
                fn, args = self._ui_q.get_nowait()
                fn(*args)
        except queue.Empty:
            pass
        self.after(30, self._poll)

    def log(self, msg: str) -> None:
        if threading.current_thread() is not threading.main_thread():
            self.post(self.log, msg)
            return
        self.log_text.configure(state="normal")
        self.log_text.insert("end", time.strftime("%H:%M:%S  ") + msg + "\n")
        lines = int(self.log_text.index("end-1c").split(".")[0])
        if lines > 500:
            self.log_text.delete("1.0", f"{lines - 500}.0")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    # ---- content / state ---------------------------------------------
    def source_for(self, screen):
        return next((s for s in self.sources if s.assign.get() == screen), None)

    def content_for(self, screen):
        src = self.source_for(screen)
        return src.content() if src else None

    def signature(self, screen):
        c, g = self.content_for(screen), self.screens[screen].geometry()
        if c is None:
            return ("none", g.bg)
        if c.kind == "solid":
            return ("solid", c.gray)
        if c.kind in PATTERNS:
            return c.key
        return ("image", c.key, g.x, g.y, g.side, g.bg, g.opaque)

    def refresh_screen(self, screen) -> None:
        src = self.source_for(screen)
        content = src.content() if src else None
        self.screens[screen].redraw(content, src.title if src else "")
        w = self.workers[screen]
        self.screens[screen].update_sync(w.link is not None, w.pending > 0,
                                         self.signature(screen))

    def refresh_all(self) -> None:
        for src in self.sources:
            src.content()           # refresh thumbnails/status even if unassigned
        for s in SCREENS:
            self.refresh_screen(s)

    def source_changed(self, src) -> None:
        src.content()
        if src.assign.get() in SCREENS:
            self.screen_changed(src.assign.get())

    def screen_changed(self, screen) -> None:
        self.refresh_screen(screen)
        self.schedule_auto_send(screen)

    def assignment_changed(self, src, prev, new) -> None:
        if not self._swapping:
            other = next(s for s in self.sources if s is not src)
            if new in SCREENS and other.assign.get() == new:
                other.assign.set(prev)       # keep one source per LCD (swaps them)
        for s in SCREENS:
            self.screen_changed(s)

    def swap(self) -> None:
        a, b = self.image_src.assign.get(), self.filter_src.assign.get()
        flip = {"LCD1": "LCD2", "LCD2": "LCD1", "None": "None"}
        self._swapping = True
        try:
            if "None" in (a, b):             # one unassigned: move the other across
                self.image_src.assign.set(flip[a])
                self.filter_src.assign.set(flip[b])
            else:
                self.image_src.assign.set(b)
                self.filter_src.assign.set(a)
        finally:
            self._swapping = False
        self.log(f"Swapped: IMAGE -> {self.image_src.assign.get()}, "
                 f"FILTER -> {self.filter_src.assign.get()}")

    def position_changed(self, screen) -> None:
        if self.link_positions.get() and not self._linking:
            g = self.screens[screen].geometry()
            other = SCREENS[1] if screen == SCREENS[0] else SCREENS[0]
            self._linking = True
            try:
                self.screens[other].set_position(g.x, g.y, g.scale)
            finally:
                self._linking = False
        self.screen_changed(screen)

    def _link_toggled(self) -> None:
        if self.link_positions.get():
            self.position_changed(SCREENS[0])     # copy LCD1's position to LCD2

    def _auto_toggled(self) -> None:
        for s in SCREENS:
            self.schedule_auto_send(s)

    # ---- MNIST loading -------------------------------------------------
    def ensure_mnist(self) -> None:
        if self._mnist_loading or render.mnist_loaded():
            return
        self._mnist_loading = True
        self.log("Loading MNIST test set…")

        def work():
            try:
                render.load_mnist()
                err = None
            except Exception as exc:
                err = str(exc)
            self.post(self._mnist_done, err)

        threading.Thread(target=work, daemon=True).start()

    def _mnist_done(self, err) -> None:
        self._mnist_loading = False
        self.mnist_error = err
        self.log(f"MNIST failed: {err}" if err else "MNIST loaded.")
        for src in self.sources:
            if src.mode.get() == "MNIST digit":
                src.changed()

    # ---- connections ---------------------------------------------------
    def refresh_ports(self, log=False) -> None:
        ports = serial_ports()
        values = [p.device for p in ports] + SIM_PORTS
        for panel in self.screens.values():
            panel.port_box.configure(values=values)
        if log:
            if ports:
                self.log("Serial ports: " + ", ".join(
                    f"{p.device} ({p.description})" for p in ports))
            else:
                self.log("No serial ports found (SIM ports are always available).")

    def _link_logger(self, screen):
        return lambda msg: self.log(f"{screen}: {msg}")

    def toggle_connection(self, screen) -> None:
        w, panel = self.workers[screen], self.screens[screen]
        if w.link is not None:
            link, w.link = w.link, None
            w.submit(link.close)
            panel.set_conn_status("● not connected", DIM_COLOR)
            self.log(f"{screen}: disconnected")
            self.refresh_screen(screen)
            return
        port = panel.port.get().strip()
        if not port:
            self.log(f"{screen}: choose a port first")
            return
        for other, ow in self.workers.items():
            if ow.link is not None and ow.link.port == port:
                self.log(f"{screen}: {port} is already used by {other}")
                return
        panel.set_conn_status(f"● connecting to {port}… (board resets)", WARN_COLOR)
        panel.connect_btn.configure(state="disabled")
        log = self._link_logger(screen)

        def job():
            return LcdLink(port, log=log).open()

        def done(link, err):
            panel.connect_btn.configure(state="normal")
            if err:
                panel.set_conn_status("● connection failed", ERR_COLOR)
                self.log(f"{screen}: {err}")
            else:
                self._attach(screen, link)

        w.submit(job, done)

    def _attach(self, screen, link) -> None:
        w, panel = self.workers[screen], self.screens[screen]
        link.log = self._link_logger(screen)
        w.link = link
        panel.port.set(link.port)
        panel.lcd_bg, panel.sent_sig = 0, None      # firmware clears to black at boot
        expected = EXPECTED_BOARD[screen]
        if link.board != expected:
            panel.set_conn_status(f"● {link.board} v{link.version} on {link.port} "
                                  f"(expected {expected})", WARN_COLOR)
            self.log(f"{screen}: WARNING – board says {link.board}, expected {expected}. "
                     f"Swap the ports if this is wrong.")
        else:
            panel.set_conn_status(f"● {link.board} v{link.version} on {link.port}", OK_COLOR)
            self.log(f"{screen}: connected to {link.board} on {link.port}")
        self.refresh_screen(screen)
        self.schedule_auto_send(screen)

    def auto_detect(self) -> None:
        if self._detecting:
            self.log("Auto-detect is already running…")
            return
        if all(w.link is not None for w in self.workers.values()):
            self.log("Auto-detect: both LCDs are already connected.")
            return
        in_use = {w.link.port for w in self.workers.values() if w.link is not None}
        ports = [p for p in candidate_ports() if p not in in_use]
        if not ports:
            self.log("Auto-detect: no unconnected USB serial ports found.")
            return
        self._detecting = True
        self.detect_btn.configure(state="disabled")
        self.log(f"Auto-detect: probing {', '.join(ports)} (boards reset, ~5 s)…")

        def work():
            found = probe_ports(ports, log=lambda m: self.log(f"Auto-detect: {m}"))
            self.post(self._auto_detect_done, found)

        threading.Thread(target=work, daemon=True).start()

    def _auto_detect_done(self, links) -> None:
        self._detecting = False
        self.detect_btn.configure(state="normal")
        for link in links:
            target = next((s for s in SCREENS if EXPECTED_BOARD[s] == link.board), None)
            if target and self.workers[target].link is None:
                self._attach(target, link)
            else:
                self.log(f"Auto-detect: {link.board} on {link.port} not used")
                link.close()
        if not links:
            self.log("Auto-detect: no v2 boards found.")

    # ---- sending -------------------------------------------------------
    def schedule_auto_send(self, screen) -> None:
        if not self.auto_send.get() or self.workers[screen].link is None:
            return
        if screen in self._auto_after:
            self.after_cancel(self._auto_after[screen])
        self._auto_after[screen] = self.after(
            AUTO_SEND_DELAY_MS, lambda: self._auto_fire(screen))

    def _auto_fire(self, screen) -> None:
        self._auto_after.pop(screen, None)
        if self.screens[screen].sent_sig != self.signature(screen):
            self.send_screen(screen, auto=True)

    def send_screen(self, screen, auto=False, on_complete=None) -> bool:
        """Queue whatever is assigned to `screen`. Returns True if something was queued."""
        w, panel = self.workers[screen], self.screens[screen]
        if w.link is None:
            if not auto:
                self.log(f"{screen}: not connected")
            return False
        if w.pending and auto:
            panel.auto_pending = True        # resend when the current job finishes
            return False
        src = self.source_for(screen)
        content = src.content() if src else None
        if src is not None and content is None:
            if not auto:
                self.log(f"{screen}: {src.title} has no valid content – see its status line")
            return False
        g, sig = panel.geometry(), self.signature(screen)
        link = w.link
        # If a job is still queued, the LCD background is uncertain: refill to be safe.
        known_bg = None if w.pending else panel.lcd_bg

        if content is None:
            steps, new_bg = [lambda: link.fill(g.bg)], g.bg
            what = "background " + ("white" if g.bg else "black")
        elif content.kind == "solid":
            steps, new_bg = [lambda: link.fill(content.gray)], content.gray
            what = content.label
        elif content.kind == "stripes":
            steps = [lambda: link.stripes(content.vertical, content.width, content.gap,
                                          content.on, content.off)]
            new_bg = None          # screen isn't one colour: next image must refill first
            what = content.label
        elif content.kind == "checker":
            steps = [lambda: link.checker(content.size, content.on, content.off)]
            new_bg = None
            what = content.label
        else:
            steps = [] if known_bg == g.bg else [lambda: link.fill(g.bg)]
            steps.append(lambda: link.show_image(content.array, g.x, g.y, g.scale,
                                                 opaque=g.opaque, bg_gray=g.bg))
            new_bg = g.bg
            what = f"{content.label} at ({g.x},{g.y}) ×{g.scale:g} ({g.side}px)"

        def job():
            t0 = time.monotonic()
            for step in steps:
                step()
            return time.monotonic() - t0

        def done(elapsed, err):
            if err:
                panel.lcd_bg, panel.sent_sig = None, None
                self.log(f"{screen}: FAILED – {err}")
                self._check_connection_lost(screen, link, err)
            else:
                panel.lcd_bg, panel.sent_sig = new_bg, sig
                self.log(f"{screen}: displayed {what} ({elapsed:.2f} s)")
            if on_complete:
                on_complete(err)

        w.submit(job, done)
        self.refresh_screen(screen)
        return True

    def _check_connection_lost(self, screen, link, err) -> None:
        """A serial/OS error (not a board reply) means the USB device went away."""
        if isinstance(err, LcdError):
            return
        w = self.workers[screen]
        if w.link is link:
            w.link = None
            w.submit(link.close)
            self.screens[screen].set_conn_status(
                "● connection lost – check the USB cable, then click Connect", ERR_COLOR)
            self.log(f"{screen}: USB connection lost. Check the cable/power, then click "
                     f"Connect (or Auto-detect).")
            self.refresh_screen(screen)

    def send_both(self) -> None:
        t0, state = time.monotonic(), {"left": 0, "errors": 0}

        def one_done(err):
            state["left"] -= 1
            state["errors"] += err is not None
            if state["left"] == 0:
                result = "with errors" if state["errors"] else "OK"
                self.log(f"Both LCDs finished {result} in {time.monotonic() - t0:.2f} s")

        for s in SCREENS:
            if self.send_screen(s, on_complete=one_done):
                state["left"] += 1
        if state["left"] == 0:
            self.log("Send BOTH: nothing sent (connect the boards first)")

    def blank_both(self) -> None:
        for s in SCREENS:
            w, panel = self.workers[s], self.screens[s]
            if w.link is None:
                continue
            link = w.link

            def done(elapsed, err, s=s, panel=panel, link=link):
                if err:
                    panel.lcd_bg = None
                    self.log(f"{s}: FAILED – {err}")
                    self._check_connection_lost(s, link, err)
                else:
                    panel.lcd_bg = 0
                    self.log(f"{s}: blanked ({elapsed:.2f} s)")
                panel.sent_sig = ("none", 0)

            w.submit(lambda link=link: link.fill(0), done)
            self.refresh_screen(s)

    def job_finished(self, screen) -> None:
        panel = self.screens[screen]
        if panel.auto_pending and self.workers[screen].pending == 0:
            panel.auto_pending = False
            if panel.sent_sig != self.signature(screen):
                self.send_screen(screen, auto=True)
        self.refresh_screen(screen)

    def _on_close(self) -> None:
        for w in self.workers.values():
            if w.link is not None:
                w.link.close()
        self.destroy()


def main():
    App().mainloop()


if __name__ == "__main__":
    main()
