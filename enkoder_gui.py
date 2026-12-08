#!/usr/bin/env -S uv run --python-preference only-system --script
# /// script
# dependencies = ["pyserial"]
# ///
"""Glitch Please - ME461 - incremental encoder GUI (PC side).

Run:   ./enkoder_gui.py                 finds the Pico by itself
       (uses the system Python: uv's own Python ships a Tk without Xft, which only has old X core fonts)
       ./enkoder_gui.py --port /dev/ttyACM0
       ./enkoder_gui.py --sim           no hardware: simulated disk going back and forth
       ./enkoder_gui.py --n 16          lines (cycles) per revolution of the disk
Pico side: enkoder_pico.py saved on the Pico as main.py.

What the GUI shows:
  - the X1 / X2 / X4 selector (sent to the Pico, used for the position),
  - the three decoders side by side: counts, counts/rev, resolution, angle,
  - a dial: the disk turned by the selected decoder's angle, with one scale tick per count,
    and ghost needles for the other two decoders,
  - the A, B, Home waveforms with the edges the selected decoder counts
    (filled triangle = counted, hollow circle = ignored by this decoder),
  - STEP CAL: a guided calibration. It first waits for the Home signal (pass Home going forward):
    the Pico zeroes the counts on that edge, which becomes 0 deg and is recorded by itself.
    Then the dial shows a target (e.g. +45, +90, back to +45 ...);
    turn the disk there by hand and press OK (or Enter). Each OK stores the counts of X1/X2/X4 against
    the expected counts and the resting A/B voltages; at the end the A/B switching levels are
    suggested from the recorded voltages. Everything is saved in calibration/ (CSV + JSON);
    APPLY sends the levels to the Pico and keeps them in calibration/last_thresholds.json
    (sent again every time the GUI starts),
  - DEBUG tick: only the voltages (A, B, Home LDR, with a volt scale and the thresholds) and the
    edge counts of A and B (how many times each sensor switched, either direction; 2N per turn) against time, with the values in large digits on the right (at the mouse cursor or now).
  - DEBUG thresholds: under the DEBUG view, "0 below" / "1 above" levels of A, B and Home (V); or drag the
    two dashed lines on a plot with the mouse. Sent to the Pico at once and kept in calibration/last_thresholds.json.
    "auto" = the Pico's learned threshold (middle of the darkest and brightest value).
  - DEBUG REC: records everything (50 Hz voltages + every edge) until pressed again, then writes
    debug/rec_<date>_analog.csv, _edges.csv and _settings.json (thresholds, direction, N).
  - HOMING (key H): the Home sensor (LDR) sits at 180 deg on the dial (0 right, 90 top), so Home is drawn there.
    1) seek: turn CCW until the Home lamp lights; the Pico zeroes the counts on that edge,
    2) return: the banner tells how many degrees and which way back to exactly 0 (X4), until AT HOME.
    Next week the motor will do the same two steps.
    Until Home has been seen once the position is unknown: the dial draws no disk, its needle points at the
    Home sensor (180 deg) and the angle shows "?". ZERO (zero at an arbitrary place) makes it unknown again.
  - FULL (key F11): full screen; the DEBUG view grows with the window.
  - FREEZE (key F): stops the waveform, analog strip, dial and table at one instant while the data
    keeps coming (last 5 min kept). Mouse wheel / arrow keys scroll back and forth in time, Ctrl+wheel or
    +/- zooms, the mouse cursor reads every signal at that instant, SAVE writes the visible window as CSV
    (debug/). LIVE (or F) goes back.
"""
import argparse, collections, csv, json, math, os, queue, sys, tempfile, threading, time
import tkinter as tk

FWD = {(0, 2), (2, 3), (3, 1), (1, 0)}      # forward AB sequence 00 -> 10 -> 11 -> 01 -> 00
SEQ = [0, 2, 3, 1]
MODES = (1, 2, 4)
CAL_STEPS = (0, 45, 90, 45, 0, 360, 0)     # targets of STEP CAL, degrees from the start position
HERE = os.path.dirname(os.path.abspath(__file__))
FONT_DIR = next((os.path.join(HERE, d) for d in ("fonts", "fontlar") if os.path.isdir(os.path.join(HERE, d))),
                os.path.join(HERE, "fonts"))
DISP = "Monocraft"                         # Minecraft-style font (fontlar/Monocraft*.ttf, OFL), bold for headings
UI_F = "Monocraft"                         # small text


def use_project_fonts():
    """Let Tk (Xft/fontconfig) see fontlar/ without installing anything: a fonts.conf that includes
    the system one plus our folder, picked up through FONTCONFIG_FILE before the first Tk window."""
    if not os.path.isdir(FONT_DIR):
        return
    if sys.platform == "win32":                        # Windows: register the fonts for this process only
        try:
            import ctypes
            for fn in os.listdir(FONT_DIR):
                if fn.lower().endswith((".ttf", ".otf")):
                    ctypes.windll.gdi32.AddFontResourceExW(os.path.join(FONT_DIR, fn), 0x10, 0)
        except Exception:
            pass
        return
    if not os.path.exists("/etc/fonts/fonts.conf"):
        return                                         # other systems: Tk falls back to its default font
    conf = os.path.join(tempfile.gettempdir(), "enkoder_gui_fonts.conf")
    with open(conf, "w") as f:
        f.write('<?xml version="1.0"?>\n<!DOCTYPE fontconfig SYSTEM "fonts.dtd">\n<fontconfig>\n'
                '  <include ignore_missing="yes">/etc/fonts/fonts.conf</include>\n'
                f'  <dir>{FONT_DIR}</dir>\n</fontconfig>\n')
    os.environ["FONTCONFIG_FILE"] = conf


use_project_fonts()
CAL_DIR = os.path.join(HERE, "calibration")
CAL_LAST = os.path.join(CAL_DIR, "last_thresholds.json")
CAL_LAST_OLD = os.path.join(HERE, "kalibrasyon", "son_esikler.json")   # before 7 Dec 23:30
DEBUG_DIR = os.path.join(HERE, "debug")
THR_DEFAULT = {"TA": [2300, 2600], "TB": [2350, 2600], "TH": [2450, 2650]}   # mV, same as FIX in enkoder_pico.py
THR_NAME = {"TA": "A", "TB": "B", "TH": "HOME"}
LOGO = os.path.join(HERE, "assets", "encoder2000_header_{}.png")   # ENCODER2000 title, slightly tilted
HEADER_THEMES = {                          # header band: background, logo, GLITCH PLEASE, small text
    "mor": dict(bg="#3a0ca3", logo="#ff4fa8", title="#ffffff", sub="#c9b8ff"),
    "lacivert": dict(bg="#10283a", logo="#e0157f", title="#ff4fa8", sub="#8fd3e0"),
}
HEAD_H = 76                                # header height (fits the tilted logo)
DIAL_S, WAVE_H, CAL_H = 300, 200, 150      # canvas sizes: the whole window fits a 1920x1080 screen
HOME_DEG = 180                             # where the LDR (Home) is on the dial (0 right, 90 top, CCW)
CAL_WIN_S = 6.0                            # analog strip window (s) at zoom 1
# theme of our game "Don't Get Caught" (neon colours, slanted bold text), on a pale turquoise background
BG, PANEL, EDGE = "#c8eef4", "#b0e2eb", "#e0157f"          # background, strips, neon pink edge
PINK, CYAN, YEL, GRN, RED = "#e0157f", "#0089a3", "#d98a00", "#0f9a55", "#d81b3a"
TXT, DIM, SHADOW = "#10283a", "#4a7486", "#9fd3de"
COL = {1: GRN, 2: CYAN, 4: PINK}
LIGHT = {1: "#c2efd6", 2: "#bfe7f2", 4: "#f7cde4"}          # light tint of each colour (selected row)
TITLE_F = (DISP, 22, "bold")
HEAD_F = (DISP, 12, "bold")
MONO_F = "Monocraft"                       # monospace too
PERIOD = 1 << 30                           # MicroPython ticks_us wraps here


def decode(old, new, pri=1):
    """One AB transition -> ({1: d, 2: d, 4: d}, error). Same rules as the Pico.
    pri: channel X1/X2 count on (1 = B, 0 = A); the other one only gives the direction."""
    z = {1: 0, 2: 0, 4: 0}
    if old == new:
        return z, False
    if (old, new) in FWD:
        d = 1
    elif (new, old) in FWD:
        d = -1
    else:
        return z, True
    pm, om = (1, 2) if pri else (2, 1)
    a = (old ^ new) & pm
    return {4: d, 2: d if a else 0, 1: d if a and not ((old | new) & om) else 0}, False


def split_levels(vals, still=0.05, binw=0.05):
    """Two-level signal -> switching levels (V) inside the widest empty gap of the resting values.
    Resting = the sample and its neighbours differ by less than `still`, so the edges do not count.
    Returns dict(lo, hi, gap, low=(min, max), high=(min, max), n) or None."""
    rest = [v for a, v, b in zip(vals, vals[1:], vals[2:]) if abs(v - a) < still and abs(b - v) < still]
    if len(rest) < 20:
        return None
    nb = int(3.3 / binw) + 1
    h = [0] * nb
    for v in rest:
        h[min(nb - 1, max(0, int(v / binw)))] += 1
    lim = max(2, 0.003 * len(rest))
    occ = [i for i in range(nb) if h[i] >= lim]
    if len(occ) < 2:
        return None
    w_bins, a, b = max((b - a, a, b) for a, b in zip(occ, occ[1:]))
    if w_bins < 2:                                       # no empty bin between the two levels
        return None
    g0, g1 = (a + 1) * binw, b * binw
    w = g1 - g0
    low = [v for v in rest if v < g0]
    high = [v for v in rest if v > g1]
    return dict(lo=g0 + 0.25 * w, hi=g1 - 0.25 * w, gap=w,
                low=(min(low), max(low)), high=(min(high), max(high)), n=len(rest))


def high_runs(seg, j):
    """(t_start, t_end) of every stretch where row[j] is 1. One rectangle per stretch instead of one per
    50 Hz sample: hundreds of canvas items per frame froze the machine (Intel iGPU, 7 Dec)."""
    runs, t0 = [], None
    for a, b in zip(seg, seg[1:]):
        if a[j] and t0 is None:
            t0 = a[0]
        if t0 is not None and (not b[j] or b is seg[-1]):
            runs.append((t0, b[0]))
            t0 = None
    return runs


class Unwrap:
    def __init__(self):
        self.last, self.off = None, 0

    def __call__(self, t):
        if self.last is not None and t < self.last - PERIOD // 2:
            self.off += PERIOD
        self.last = t
        return (t + self.off) / 1e6


def parse(line, q):
    p = line.strip().split(",")
    try:
        if p[0] == "S" and len(p) in (10, 14, 16):
            v = tuple(int(x) for x in p[1:])
            q.put(("S",) + v + (0,) * (15 - len(v)))
        elif p[0] == "E" and len(p) == 4:
            q.put(("E",) + tuple(int(x) for x in p[1:]))
    except ValueError:
        pass


class SerialSource(threading.Thread):
    def __init__(self, port, q):
        super().__init__(daemon=True)
        import serial
        if port is None:
            from serial.tools import list_ports
            for p in list_ports.comports():
                if p.vid == 0x2E8A:          # Raspberry Pi (MicroPython on RP2040 / RP2350)
                    port = p.device
                    break
        if port is None:
            raise SystemExit("Pico not found. Plug it in or give --port.")
        self.name = port
        self.q = q
        self.ser = serial.Serial(port, 115200, timeout=0.1)
        self.ser.write(b"\x03\x03")          # stop whatever runs ...
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        self.ser.write(b"\x04")              # ... soft reboot -> main.py starts fresh

    def run(self):
        import os
        log = None
        if self.log:
            os.makedirs(os.path.dirname(self.log), exist_ok=True)
            log = open(self.log, "w")
        t0 = time.time()
        while True:
            line = self.ser.readline()
            if line:
                txt = line.decode(errors="ignore")
                parse(txt, self.q)
                if log:
                    log.write("%.3f,%s\n" % (time.time() - t0, txt.strip()))
                    log.flush()

    def send(self, s):
        self.ser.write((s + "\n").encode())
        if getattr(self, "log", None):
            with open(self.log, "a") as f:
                f.write("cmd,%s\n" % s)


class SimSource(threading.Thread):
    """Fake disk: N cycles/rev, Home mark at 0 deg (half a period wide), moves back and forth."""
    def __init__(self, q, n):
        super().__init__(daemon=True)
        self.name, self.q, self.n = "simulation", q, n
        self.c = {1: 0, 2: 0, 4: 0}
        self.err = self.homes = 0
        self.mode, self.home_zero = 4, True
        self.sgn = 1
        self.pri = 1

    def send(self, s):
        if s in ("P1", "P0"):
            self.pri = int(s[1])
        if s in ("D1", "D0"):
            self.sgn = -1 if s == "D1" else 1
        if s in ("M1", "M2", "M4"):
            self.mode = int(s[1])
        elif s == "Z":
            self.c = {1: 0, 2: 0, 4: 0}
            self.err = self.homes = 0
        elif s in ("R1", "R0"):
            self.home_zero = s == "R1"

    def run(self):
        t0 = time.time()
        idx = None
        h = 0
        nxt = 0.0
        while True:
            t = time.time() - t0
            # disk angle in revolutions: starts away from Home and first turns back (CW), so the panel
            # shows "position unknown" for a few seconds; the first forward Home entry is at ~4.5 s
            rev = 0.4 - 1.3 * math.sin(2 * math.pi * t / 10)
            new_idx = math.floor(rev * self.n * 4)
            if idx is None:
                idx = new_idx
            while idx != new_idx:                              # one quarter cycle at a time
                old = SEQ[idx % 4]
                idx += 1 if new_idx > idx else -1
                ab = SEQ[idx % 4]
                d, e = decode(old, ab, self.pri)
                for m in MODES:
                    self.c[m] += d[m] * self.sgn
                self.err += e
                self.q.put(("E", int(t * 1e6) % PERIOD, ab, h))
            hn = 1 if (rev % 1.0) < 0.5 / self.n else 0
            if hn != h:
                h = hn
                if h:
                    self.homes += 1
                    if self.home_zero:
                        self.c = {1: 0, 2: 0, 4: 0}
                self.q.put(("E", int(t * 1e6) % PERIOD, SEQ[idx % 4], h))
            if t >= nxt:
                nxt = t + 0.02
                ab = SEQ[idx % 4]
                gr = lambda bit: (50000 if bit else 8000) + int(1500 * math.sin(t * 37 + bit))
                self.q.put(("S", int(t * 1e6) % PERIOD, self.c[1], self.c[2], self.c[4],
                            ab, h, self.err, self.homes, self.mode,
                            gr(ab >> 1), gr(ab & 1), 58000 if h else 15000, 36500, 29000, 29000))
            time.sleep(0.001)


class App:
    WIN_S = 3.0          # waveform window (s)

    def __init__(self, root, src, n):
        self.root, self.src = root, src
        self.q = src.q
        self.n = tk.IntVar(value=n)
        self.mode = tk.IntVar(value=4)
        self.home_zero = tk.BooleanVar(value=True)
        self.reverse = tk.BooleanVar(value=False)           # 7 Dec 20:24 REC (A/B re-mounted): with D0, CCW counts up
        self.pri = tk.IntVar(value=1)                       # X1/X2 count on: 1 = B, 0 = A
        self.home_dark = tk.BooleanVar(value=True)
        self.show_cal = tk.BooleanVar(value=True)
        self.debug = tk.BooleanVar(value=False)
        self.jitter = tk.BooleanVar(value=True)
        self.sgn = 1
        # (t, aoA V, aoB V, ldr V, A, B, H, hmid V, amid V, bmid V, x1, x2, x4), 50 Hz, last 5 min
        self.cal = collections.deque(maxlen=15000)
        self.rows = []                                     # list(self.cal), once per frame
        self.frozen = False                                # FREEZE (debug)
        self.view_end = None                               # right edge of the graphs while frozen
        self.zoom = 1.0
        self.cursor = {}                                   # canvas -> mouse x
        self.flip = {"A": None, "B": None}                 # AO voltage where the module's D0 last flipped
        self.c = {1: 0, 2: 0, 4: 0}
        self.ab, self.h, self.err, self.homes = 0, 0, 0, 0
        self.now = None
        self.last_data = time.time()
        self.unwrap = Unwrap()
        self.events = collections.deque(maxlen=20000)      # (t, ab, h)
        self.hist = collections.deque(maxlen=200)          # (t, x4) for the speed
        self.flash_until = 0
        self.home_flash_until = 0
        self.turns = 0                                     # +1 per Home pass going forward, -1 going back
        self.ecnt = [0, 0]                                 # edges seen on A and on B (DEBUG), since ZERO
        self.rec = None                                    # DEBUG REC: {"t0", "rows", "events"}
        self.homing = None                                 # HOMING: {"phase": "seek" | "return", ...}
        self.homed = False
        self.last_dir = 1
        self.t0 = time.time()
        self.wiz = None                                    # STEP CAL state
        self.cal_steps = CAL_STEPS
        self.thr_saved = None
        self.thr = {k: list(v) for k, v in THR_DEFAULT.items()}   # (0 below, 1 above) in mV
        self.thr_auto = {k: tk.BooleanVar(value=False) for k in THR_DEFAULT}
        self.thr_var = {k: (tk.DoubleVar(), tk.DoubleVar()) for k in THR_DEFAULT}
        self.drag = None
        self._geom = []
        self.build()
        self.src.send("M4")
        self.src.send("R1")
        self.src.send("D1" if self.reverse.get() else "D0")
        self.src.send("HD1")
        self.src.send("F1")
        try:                                               # last saved levels
            with open(CAL_LAST if os.path.exists(CAL_LAST) else CAL_LAST_OLD) as f:
                self.thr_saved = json.load(f)
            for k in THR_DEFAULT:
                if isinstance(self.thr_saved.get(k), list) and len(self.thr_saved[k]) == 2:
                    self.thr[k] = [int(v) for v in self.thr_saved[k]]
            if "reverse" in self.thr_saved:
                self.reverse.set(bool(self.thr_saved["reverse"]))
                self.sgn = -1 if self.reverse.get() else 1
            # X1/X2 always count on B (8 Dec: the A/B selector was removed)
            for k in self.thr_saved.get("auto", []):
                if k in self.thr_auto:
                    self.thr_auto[k].set(True)
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            self.thr_saved = None
        for k in THR_DEFAULT:                              # GUI and Pico agree from the start
            self.thr_sync_ui(k)
            self.thr_send(k)
        self.src.send("D1" if self.reverse.get() else "D0")
        self.src.send(f"P{self.pri.get()}")
        self.tick()

    # ---------- neon helpers ----------
    def neon_text(self, c, x, y, text, font, col, anchor="w", ghost=False):
        """Slanted bold text in a neon colour (no shadow, no ghost copies)."""
        c.create_text(x, y, text=text, font=font, fill=col, anchor=anchor)

    def scanlines(self, c, w, h):
        """Faint 'old TV' lines on the background (drawn once, under everything)."""
        for y in range(0, h, 3):
            c.create_line(0, y, w, y, fill="#bde8ef", tags="bg")

    def frame(self, c, w, h):
        c.create_rectangle(1, 1, w - 2, h - 2, outline=EDGE, width=2, tags="bg")

    def clear(self, c, w, h, frame=True):
        """Wipe last frame but keep the static background (scanlines + frame).
        Redrawing ~265 lines every frame hung the Intel GPU under Xwayland."""
        if getattr(c, "_bgsize", None) != (w, h):        # window resized: new background
            c.delete("all")
            c._bgsize = (w, h)
        if not c.find_withtag("bg"):
            c.delete("all")
            self.scanlines(c, w, h)
            if frame:
                self.frame(c, w, h)
            return
        c.addtag_all("old")
        c.dtag("bg", "old")
        c.dtag("ctl", "old")                             # embedded widgets (DEBUG threshold boxes) stay
        c.delete("old")

    @staticmethod
    def csize(c, w0, h0):
        """Current canvas size (the canvases stretch with the window); requested size before mapping."""
        w, h = c.winfo_width(), c.winfo_height()
        return (w if w > 1 else w0), (h if h > 1 else h0)

    def apply_weights(self):
        """Which rows/columns take the extra space when the window grows."""
        dbg = self.debug.get()
        for i, wgt in ((2, 0), (3, 0), (4, 3), (5, 2), (6, 0), (7, 2)):
            self.root.rowconfigure(i, weight=1 if dbg else wgt)
        for i in range(2):
            self.root.columnconfigure(i, weight=1)

    def button(self, parent, text, cmd):
        return tk.Button(parent, text=text, command=cmd, bg=PANEL, fg=TXT, activebackground=PINK,
                         activeforeground="white", relief="flat", bd=0, highlightthickness=1,
                         highlightbackground=EDGE, font=HEAD_F, padx=10, pady=2)

    def check(self, parent, text, var, cmd):
        return tk.Checkbutton(parent, text=text, variable=var, command=cmd, bg=BG, fg=TXT,
                              selectcolor=PANEL, activebackground=BG, activeforeground=YEL,
                              highlightthickness=0, font=(UI_F, 10))

    # ---------- layout ----------
    def build(self):
        r = self.root
        r.title("ENCODER2000 - Glitch Please - incremental encoder (X1 / X2 / X4)")
        r.configure(bg=BG)
        self.head = tk.Canvas(r, width=1000, height=HEAD_H, bg=BG, highlightthickness=0)
        self.head.grid(row=0, column=0, columnspan=2, padx=0, pady=(0, 4), sticky="ew")   # full-width band
        top = tk.Frame(r, bg=BG)
        top.grid(row=1, column=0, columnspan=2, sticky="ew", padx=10, pady=(2, 2))
        self.status = tk.Label(top, text="", font=(UI_F, 10), bg=BG, fg=DIM)
        self.status.pack(side="left")
        tk.Checkbutton(top, text="DEBUG", variable=self.debug, command=self.debug_changed, bg=BG, fg=PINK,
                       selectcolor=PANEL, activebackground=BG, activeforeground=PINK, highlightthickness=0,
                       font=HEAD_F).pack(side="left", padx=(4, 4))
        self.button(top, "ZERO", self.zero).pack(side="right", padx=8)

        sel = self.sel_frame = tk.Frame(r, bg=BG)
        sel.grid(row=2, column=0, columnspan=2, sticky="ew", padx=10, pady=4)
        tk.Label(sel, text="DECODING", font=HEAD_F, bg=BG, fg=YEL).pack(side="left", padx=(0, 10))
        self.mode_btn = {}
        for m in MODES:
            b = tk.Radiobutton(sel, text=f"X{m}", value=m, variable=self.mode, indicatoron=0,
                               font=(DISP, 18, "bold"), width=5, command=self.mode_changed,
                               bg=PANEL, selectcolor=COL[m], fg=COL[m], activebackground=COL[m],
                               relief="flat", bd=0, highlightthickness=2, highlightbackground=COL[m], pady=2)
            b.pack(side="left", padx=6)
            self.mode_btn[m] = b

        self.banner = tk.Label(r, text="", font=(DISP, 15, "bold"), bg=BG, fg=YEL, height=1)
        self.banner.grid(row=3, column=0, columnspan=2, sticky="ew", padx=10, pady=(2, 0))

        self.dial = tk.Canvas(r, width=DIAL_S, height=DIAL_S, bg=BG, highlightthickness=0)
        self.dial.grid(row=4, column=0, padx=10, pady=4, sticky="nsew")

        side = self.right_frame = tk.Frame(r, bg=BG)       # right column: table card + stat cards
        side.grid(row=4, column=1, sticky="nsew", padx=10, pady=10)
        right = tk.Frame(side, bg=PANEL, highlightthickness=2, highlightbackground=EDGE)
        right.pack(side="top", anchor="n", fill="x")
        heads = ["", "counts", "counts / rev", "resolution", "angle"]
        for j, hd in enumerate(heads):
            tk.Label(right, text=hd, font=HEAD_F, bg=PANEL, fg=YEL,
                     width=12 if j else 6).grid(row=0, column=j, pady=(6, 2))
        self.cells = {}
        for i, m in enumerate(MODES, start=1):
            row = []
            for j in range(5):
                lb = tk.Label(right, text="", font=(MONO_F, 15), bg=PANEL, width=12 if j else 6, fg=COL[m])
                lb.grid(row=i, column=j, pady=2, sticky="nsew")
                row.append(lb)
            self.cells[m] = row
        self.big = tk.Label(right, text="", font=(DISP, 22, "bold"), bg=PANEL)
        self.big.grid(row=4, column=0, columnspan=5, pady=(8, 10))
        cards = tk.Frame(side, bg=BG)                    # separate bubbles: speed, turn, Home, missed edges
        cards.pack(side="top", anchor="n", fill="x", pady=(14, 0))
        self.card = {}
        for j, (key, title, unit, col) in enumerate((("speed", "SPEED", "rpm", CYAN), ("turn", "TURN", "turns", YEL),
                                                       ("home", "HOME", "passes", PINK),
                                                       ("dir", "DIRECTION", "seen from above", GRN))):
            cards.columnconfigure(j, weight=1, uniform="card")
            f = tk.Frame(cards, bg=PANEL, highlightthickness=2, highlightbackground=col)
            f.grid(row=0, column=j, sticky="nsew", padx=(0 if j == 0 else 6, 0))
            t = tk.Label(f, text=title, font=(UI_F, 10), bg=PANEL, fg=DIM)
            t.pack(pady=(8, 0))
            v = tk.Label(f, text="0", font=(DISP, 24, "bold"), bg=PANEL, fg=col)
            v.pack(pady=(2, 0))
            u = tk.Label(f, text=unit, font=(UI_F, 9), bg=PANEL, fg=DIM)
            u.pack(pady=(0, 8))
            self.card[key] = (f, t, v, u)

        self.wave = tk.Canvas(r, width=1000, height=WAVE_H, bg=BG, highlightthickness=0)
        self.wave.grid(row=5, column=0, columnspan=2, padx=10, pady=(4, 2), sticky="nsew")

        calbar = self.calbar = tk.Frame(r, bg=BG)
        calbar.grid(row=6, column=0, columnspan=2, sticky="ew", padx=10)
        tk.Label(calbar, text="CALIBRATION", font=HEAD_F, bg=BG, fg=YEL).pack(side="left", padx=(0, 6))
        self.check(calbar, "show", self.show_cal, self.toggle_cal).pack(side="left")
        self.check(calbar, "Reverse direction", self.reverse, self.dir_changed).pack(side="left", padx=10)
        self.check(calbar, "Jitter filter", self.jitter,
                   lambda: self.src.send("F1" if self.jitter.get() else "F0")).pack(side="left", padx=10)
        self.check(calbar, "Home = LDR shaded", self.home_dark,
                   lambda: self.src.send("HD1" if self.home_dark.get() else "HD0")).pack(side="left", padx=10)
        self.button(calbar, "RE-LEARN", lambda: self.src.send("HC")).pack(side="left", padx=6)
        self.wiz_btn = self.button(calbar, "STEP CAL", self.wiz_start)
        self.wiz_btn.pack(side="left", padx=6)
        self.ok_btn = tk.Button(calbar, text="OK  ✓", command=self.wiz_ok, bg=YEL, fg="white",
                                activebackground=PINK, activeforeground="white", relief="flat", bd=0,
                                font=(DISP, 13, "bold"), padx=16, pady=2)
        self.cancel_btn = self.button(calbar, "CANCEL", self.wiz_cancel)
        r.bind("<Return>", lambda e: self.wiz_ok())
        r.bind("<KP_Enter>", lambda e: self.wiz_ok())
        r.bind("<Escape>", lambda e: (self.wiz_cancel(), self.homing_end(cancel=True)))
        r.bind("<F11>", lambda e: self.toggle_full())
        r.bind("<KeyPress-h>", lambda e: None if isinstance(r.focus_get(), (tk.Spinbox, tk.Entry))
               else self.homing_start())
        key = lambda f: (lambda e: None if isinstance(r.focus_get(), (tk.Spinbox, tk.Entry)) else f())
        r.bind("<KeyPress-f>", key(self.toggle_freeze))       # (not while typing in a number box)
        r.bind("<KeyPress-F>", key(self.toggle_freeze))
        r.bind("<Left>", key(lambda: self.pan(-0.1)))
        r.bind("<Right>", key(lambda: self.pan(0.1)))
        for k in ("<plus>", "<KP_Add>", "<equal>"):
            r.bind(k, key(lambda: self.zoom_by(1 / 1.25)))
        for k in ("<minus>", "<KP_Subtract>"):
            r.bind(k, key(lambda: self.zoom_by(1.25)))
        self.dbg = tk.Canvas(r, width=1000, height=700, bg=BG, highlightthickness=0)   # DEBUG view
        self.dbg.grid(row=2, column=0, columnspan=2, rowspan=6, padx=10, pady=(4, 10), sticky="nsew")
        self.dbg.grid_remove()
        self.calc = tk.Canvas(r, width=1000, height=CAL_H, bg=BG, highlightthickness=0)
        self.calc.grid(row=7, column=0, columnspan=2, padx=10, pady=(4, 10), sticky="nsew")
        self.thr_bar = tk.Frame(r, bg=BG)                  # DEBUG: threshold settings
        self.thr_bar.grid(row=8, column=0, columnspan=2, sticky="ew", padx=10, pady=(0, 8))
        self.thr_ctl = {}                                # threshold boxes, placed next to each DEBUG plot
        for k in THR_DEFAULT:
            f = tk.Frame(self.dbg, bg=PANEL)
            for j, lab in ((1, "1 above"), (0, "0 below")):
                row = 0 if j == 1 else 1
                tk.Label(f, text=lab, font=(UI_F, 9), bg=PANEL, fg=DIM).grid(row=row, column=0, sticky="w")
                sb = tk.Spinbox(f, from_=0.0, to=3.3, increment=0.05, width=5, format="%.2f",
                                textvariable=self.thr_var[k][j], command=lambda k=k: self.thr_from_ui(k),
                                bg="white", fg=TXT, relief="flat", font=(MONO_F, 10, "bold"))
                sb.grid(row=row, column=1, padx=(4, 0), pady=1)
                sb.bind("<Return>", lambda e, k=k: self.thr_from_ui(k))
                sb.bind("<FocusOut>", lambda e, k=k: self.thr_from_ui(k))
            tk.Checkbutton(f, text="auto", variable=self.thr_auto[k], command=lambda k=k: self.thr_from_ui(k),
                           bg=PANEL, fg=TXT, selectcolor="white", activebackground=PANEL,
                           highlightthickness=0, font=(UI_F, 9)).grid(row=0, column=2, padx=(6, 0))
            self.thr_ctl[k] = f
        self.button(self.thr_bar, "THRESHOLD DEFAULTS", self.thr_defaults).pack(side="left", padx=(0, 8))
        self.check(self.thr_bar, "Zero at Home", self.home_zero,          # DEBUG only (8 Dec)
                   lambda: self.src.send("R1" if self.home_zero.get() else "R0")).pack(side="left", padx=8)
        self.freeze_btn = self.button(self.thr_bar, "FREEZE ❚❚", self.toggle_freeze)   # DEBUG only (8 Dec)
        self.freeze_btn.pack(side="left", padx=(16, 4))
        self.save_btn = self.button(self.thr_bar, "SAVE", self.save_view)
        self.freeze_lbl = tk.Label(self.thr_bar, text="", font=(DISP, 10, "bold"), bg=BG, fg=PINK)
        self.freeze_lbl.pack(side="left", padx=6)
        self.rec_btn = tk.Button(self.thr_bar, text="●  REC", command=self.toggle_rec, bg=PANEL, fg=RED,
                                 activebackground=RED, activeforeground="white", relief="flat", bd=0,
                                 highlightthickness=1, highlightbackground=RED,
                                 font=(DISP, 13, "bold"), padx=12, pady=2, width=12)
        self.rec_btn.pack(side="left", padx=(16, 4))
        self.rec_lbl = tk.Label(self.thr_bar, text="", font=(MONO_F, 9), bg=BG, fg=DIM)
        self.rec_lbl.pack(side="left", padx=4)
        self.thr_bar.grid_remove()
        self.dbg.bind("<ButtonPress-1>", self.drag_start)
        self.dbg.bind("<B1-Motion>", self.drag_move)
        self.dbg.bind("<ButtonRelease-1>", self.drag_end)
        for c in (self.wave, self.calc, self.dbg):
            c.bind("<Motion>", lambda e, c=c: self.cursor.__setitem__(c, e.x))
            c.bind("<Leave>", lambda e, c=c: self.cursor.pop(c, None))
            c.bind("<Button-4>", lambda e: self.pan(-0.1))
            c.bind("<Button-5>", lambda e: self.pan(0.1))
            c.bind("<Control-Button-4>", lambda e: self.zoom_by(1 / 1.25))
            c.bind("<Control-Button-5>", lambda e: self.zoom_by(1.25))
            c.bind("<MouseWheel>", lambda e: self.zoom_by(1 / 1.25 if e.delta > 0 else 1.25)
                   if e.state & 4 else self.pan(-0.1 if e.delta > 0 else 0.1))
        self.apply_weights()
        self.mode_changed(first=True)
        self.draw_head(4)          # static header, drawn once

    # ---------- FREEZE (debug) ----------
    def toggle_freeze(self):
        if not self.frozen and not self.debug.get():     # FREEZE lives in DEBUG only
            return
        if not self.frozen:
            if self.now is None:
                return
            self.frozen, self.view_end = True, self.now
            self.freeze_btn.config(text="LIVE ▶", bg=YEL, fg="white")
            self.save_btn.pack(side="left", padx=4, after=self.freeze_btn)
        else:
            self.frozen, self.zoom = False, 1.0
            self.freeze_btn.config(text="FREEZE ❚❚", bg=PANEL, fg=TXT)
            self.save_btn.pack_forget()
            self.freeze_lbl.config(text="")

    def pan(self, frac):
        if not self.debug.get():
            return
        if not self.frozen:
            self.toggle_freeze()
        if not self.frozen or not self.rows:
            return
        span = self.view_win()
        lo = self.rows[0][0] + span
        self.view_end = min(self.now, max(lo, self.view_end + frac * span))

    def zoom_by(self, f):
        self.zoom = min(20.0, max(0.05, self.zoom * f))

    def view_win(self):
        return (CAL_WIN_S if self.debug.get() else self.WIN_S) * self.zoom

    # ---------- thresholds (DEBUG) ----------
    def thr_sync_ui(self, k):
        lo, hi = self.thr[k]
        self.thr_var[k][0].set(round(lo / 1000, 2))
        self.thr_var[k][1].set(round(hi / 1000, 2))

    def thr_send(self, k):
        if self.thr_auto[k].get():
            self.src.send(f"{k}0")
        else:
            self.src.send(f"{k}{self.thr[k][0]},{self.thr[k][1]}")

    def thr_save(self):
        d = dict(self.thr_saved or {})
        d.update({k: self.thr[k] for k in THR_DEFAULT})
        d["auto"] = [k for k in THR_DEFAULT if self.thr_auto[k].get()]
        d["reverse"] = self.reverse.get()
        d["count_on"] = "B" if self.pri.get() else "A"
        d["date"] = time.strftime("%Y-%m-%d %H:%M:%S")
        self.thr_saved = d
        os.makedirs(CAL_DIR, exist_ok=True)
        with open(CAL_LAST, "w") as f:
            json.dump(d, f, indent=2)

    def thr_from_ui(self, k):
        """Spinbox / auto changed: check, send to the Pico, save."""
        try:
            lo = int(round(float(self.thr_var[k][0].get()) * 1000))
            hi = int(round(float(self.thr_var[k][1].get()) * 1000))
        except (tk.TclError, ValueError):
            self.thr_sync_ui(k)
            return
        lo = max(10, min(lo, 3250))
        hi = max(lo + 20, min(hi, 3290))                 # 1-level must stay above the 0-level
        self.thr[k] = [lo, hi]
        self.thr_sync_ui(k)
        self.thr_send(k)
        self.thr_save()

    def thr_defaults(self):
        for k, v in THR_DEFAULT.items():
            self.thr[k] = list(v)
            self.thr_auto[k].set(False)
            self.thr_sync_ui(k)
            self.thr_send(k)
        self.thr_save()

    def drag_start(self, e):
        """Grab the nearest dashed threshold line of a voltage plot (DEBUG view)."""
        self.drag = None
        for k, yt, ph, x0, x1 in self._geom:
            if not (x0 <= e.x <= x1 and yt - 6 <= e.y <= yt + ph + 6) or self.thr_auto[k].get():
                continue
            ys = [yt + ph - v / 3300 * ph for v in self.thr[k]]
            j = min((0, 1), key=lambda j: abs(ys[j] - e.y))
            if abs(ys[j] - e.y) <= 12:
                self.drag = (k, j, yt, ph)
            return

    def drag_move(self, e):
        if not self.drag:
            return
        k, j, yt, ph = self.drag
        v = int(round((yt + ph - e.y) / ph * 3300 / 10)) * 10
        v = max(10, min(3290, v))
        if j == 0:
            v = min(v, self.thr[k][1] - 20)
        else:
            v = max(v, self.thr[k][0] + 20)
        self.thr[k][j] = v
        self.thr_sync_ui(k)

    def drag_end(self, e):
        if self.drag:
            k = self.drag[0]
            self.drag = None
            self.thr_send(k)
            self.thr_save()

    # ---------- HOMING ----------
    def dir_words(self):
        """(counts up, counts down) as seen from above."""
        return ("CW ↻", "CCW ↺") if self.reverse.get() else ("CCW ↺", "CW ↻")

    def homing_start(self):
        if self.wiz or self.homing:
            return
        self.homing = dict(phase="seek", wrong=False, at_since=None)
        self.src.send("R1")                              # the Pico zeroes the counts on the Home edge

    def homing_found(self):
        if self.last_dir < 0:                            # came in from the other side of the tab
            self.homing["wrong"] = True
            return
        self.homing.update(phase="return", wrong=False)
        self.homed = True

    def homing_end(self, cancel=False):
        if not self.homing:
            return
        self.homing = None
        self.src.send("R1" if self.home_zero.get() else "R0")
        if not cancel:
            self.banner.config(text=f"HOMED ✓   disk at Home (LDR at {HOME_DEG}°)", bg=LIGHT[1], fg=GRN)
            self.flash_until = time.time() + 3

    def homing_banner(self):
        h = self.homing
        up, down = self.dir_words()
        if h["phase"] == "seek":
            txt = (f"HOMING:  turn {up} until the HOME lamp lights  (LDR at {HOME_DEG}°)" if not h["wrong"] else
                   f"HOMING:  came into Home turning {down} — go back past it and come in {up}")
            self.banner.config(text=txt, bg=LIGHT[4], fg=PINK)
            return
        cpr = 4 * max(1, self.n.get())
        k = self.c[4] % cpr
        e = (k if k <= cpr // 2 else k - cpr) * 360 / cpr    # degrees from Home, shortest way
        if k == 0:
            if h["at_since"] is None:
                h["at_since"] = time.time()
            self.banner.config(text="AT HOME ✓   0.0°", bg=LIGHT[1], fg=GRN)
            if time.time() - h["at_since"] > 1.0:        # held still on 0 for 1 s
                self.homing_end()
            return
        h["at_since"] = None
        way = down if e > 0 else up
        self.banner.config(text=f"HOME FOUND ✓   now turn {abs(e):.1f}° {way} back to 0 (Home)",
                           bg=LIGHT[4], fg=PINK)

    # ---------- DEBUG REC ----------
    def toggle_rec(self):
        if self.rec is None:
            self.rec = dict(t0=time.time(), rows=[], events=[], ecnt0=list(self.ecnt))
            self.rec_btn.config(text="■  STOP", bg=RED, fg="white")
            self.rec_lbl.config(text="")
            return
        r_, self.rec = self.rec, None
        self.rec_btn.config(text="●  REC", bg=PANEL, fg=RED)
        if not r_["rows"]:
            self.rec_lbl.config(text="no data")
            return
        os.makedirs(DEBUG_DIR, exist_ok=True)
        base = os.path.join(DEBUG_DIR, "rec_" + time.strftime("%Y%m%d_%H%M%S"))
        t0 = r_["rows"][0][0]
        with open(base + "_analog.csv", "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["t_s", "aoA_V", "aoB_V", "ldr_V", "A", "B", "home", "home_thr_V", "A_thr_V", "B_thr_V",
                         "x1", "x2", "x4", "A_edges", "B_edges"])
            for q_ in r_["rows"]:
                wr.writerow([round(q_[0] - t0, 4)] + [round(v, 4) if isinstance(v, float) else v for v in q_[1:]])
        with open(base + "_edges.csv", "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["t_s", "A", "B", "home"])
            for t, ab, h in r_["events"]:
                wr.writerow([round(t - t0, 6), (ab >> 1) & 1, ab & 1, h])
        with open(base + "_settings.json", "w") as f:
            json.dump(dict(date=time.strftime("%Y-%m-%d %H:%M:%S"), N=self.n.get(),
                           duration_s=round(r_["rows"][-1][0] - t0, 2), rows=len(r_["rows"]),
                           edges=len(r_["events"]), thresholds_mV=self.thr,
                           auto=[k for k in THR_DEFAULT if self.thr_auto[k].get()],
                           reverse=self.reverse.get(), count_on="B" if self.pri.get() else "A",
                           home_zero=self.home_zero.get(), jitter_filter=self.jitter.get()), f, indent=2)
        self.rec_lbl.config(text=f"saved {os.path.relpath(base, HERE)}_*  ({r_['rows'][-1][0] - t0:.1f} s, "
                                 f"{len(r_['events'])} edges)")

    def toggle_full(self):
        on = not self.root.attributes("-fullscreen")
        self.root.attributes("-fullscreen", on)

    def debug_changed(self):
        self.apply_weights()
        if not self.debug.get() and self.frozen:         # leaving DEBUG: back to live
            self.toggle_freeze()
        normal = [self.sel_frame, self.banner, self.dial, self.right_frame, self.wave, self.calbar]
        if self.show_cal.get():
            normal.append(self.calc)
        if self.debug.get():
            for w in normal:
                w.grid_remove()
            self.dbg.grid()
            self.thr_bar.grid()
        else:
            self.dbg.grid_remove()
            self.thr_bar.grid_remove()
            for w in normal:
                w.grid()

    def draw_debug(self):
        """DEBUG view: A, B, LDR voltages and X1/X2/X4 counts against time, values on the right."""
        c = self.dbg
        W, H = max(700, c.winfo_width()), max(450, c.winfo_height())
        if getattr(self, "_dbg_size", None) != (W, H):  # window resized: redraw the background
            c.delete("all")
            self._dbg_size = (W, H)
        self.clear(c, W, H)
        rows = self.rows
        if len(rows) < 2 or self.now is None:
            return
        x0, x1 = 64, W - 270
        t1 = self.t_right()
        win = self.view_win()
        t0 = t1 - win
        X = lambda t: x0 + (t - t0) / win * (x1 - x0)
        seg = [p for p in rows if t0 <= p[0] <= t1]
        if len(seg) < 2:
            return
        step = max(1, len(seg) // 1500)                  # at most ~1500 points per line
        pts_seg = seg[::step]
        cx_ = self.cursor.get(c)
        on_cur = cx_ is not None and x0 <= cx_ <= x1
        tc = t0 + (cx_ - x0) / (x1 - x0) * win if on_cur else t1
        rc = self.row_at(tc, seg)
        # time axis grid (1 s or finer)
        dt = next(v for v in (0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 30, 60) if win / v <= 12)
        k = math.ceil((t0 - t1) / dt)
        while t1 + k * dt <= t1 + 1e-9:
            x = X(t1 + k * dt)
            c.create_line(x, 8, x, H - 24, fill="#9fd3de")
            c.create_text(x, H - 12, text=f"{k * dt:+g} s" if k else "0", font=(MONO_F, 9), fill=DIM)
            k += 1
        plots = [("A  AO", 1, 4, 8, PINK, "TA"), ("B  AO", 2, 5, 9, CYAN, "TB"), ("HOME LDR", 3, 6, 7, YEL, "TH")]
        self._geom = []
        gap, top = 14, 8
        ph = int((H - 34 - top - 3 * gap) * 0.22)         # three voltage plots, the counts get the rest
        for i, (name, jv, jd, jt, col, tk_) in enumerate(plots):
            yt = top + i * (ph + gap)
            Y = lambda v, yt=yt: yt + ph - min(max(v, 0), 3.3) / 3.3 * ph
            c.create_rectangle(x0, yt, x1, yt + ph, fill=PANEL, outline="")
            for ta, tb in high_runs(seg, jd):            # digital state as shading, one box per run
                c.create_rectangle(X(ta), yt, X(tb), yt + ph, fill="#c9eef4", outline="")
            for v in (0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0):  # volt scale
                c.create_line(x0, Y(v), x1, Y(v), fill="#8fc9d4", dash=(1, 3))
                c.create_text(x0 - 4, Y(v), text=f"{v:.1f}", anchor="e", font=(MONO_F, 8), fill=DIM)
            self._geom.append((tk_, yt, ph, x0, x1))
            thr = seg[-1][jt]
            auto = self.thr_auto[tk_].get()
            if not auto:                                 # fixed levels: hysteresis band + two draggable lines
                lo_v, hi_v = self.thr[tk_][0] / 1000, self.thr[tk_][1] / 1000
                c.create_rectangle(x0, Y(hi_v), x1, Y(lo_v), fill="#f3d9e8", outline="", stipple="gray50")
                for v, lab in ((hi_v, f"1 above {hi_v:.2f} V"), (lo_v, f"0 below {lo_v:.2f} V")):
                    c.create_line(x0, Y(v), x1, Y(v), fill=EDGE, width=2, dash=(8, 4))
                    c.create_text(x1 - 4, Y(v) - 2 if v == hi_v else Y(v) + 2,
                                  anchor="se" if v == hi_v else "ne", text=lab,
                                  font=(DISP, 9, "bold"), fill=EDGE)
            elif thr is not None:
                c.create_line(x0, Y(thr), x1, Y(thr), fill=TXT, dash=(6, 3))
                c.create_text(x1 - 4, Y(thr) - 2, anchor="se", text=f"auto threshold {thr:.2f} V",
                              font=(MONO_F, 8), fill=TXT)
            line = []
            for p in pts_seg:
                line += [X(p[0]), Y(p[jv])]
            c.create_line(*line, fill=col, width=2)
            self.neon_text(c, x0 + 6, yt + 10, name + "  (V)", (DISP, 10, "bold"), col)
            # right: value in large digits
            c.create_text(x1 + 14, yt + 14, anchor="w", text=name, font=HEAD_F, fill=col)
            c.create_text(W - 12, yt + 14, anchor="e", text=f"state {rc[jd]}", font=(UI_F, 9), fill=TXT)
            c.create_text(x1 + 14, yt + 44, anchor="w", text=f"{rc[jv]:.3f} V",
                          font=(DISP, 22, "bold"), fill=col)
            tag = "ctl_" + tk_
            if not c.find_withtag(tag):                  # threshold boxes under the value (created once)
                c.create_window(x1 + 14, yt + 64, window=self.thr_ctl[tk_], anchor="nw", tags=("ctl", tag))
            else:
                c.coords(tag, x1 + 14, yt + 64)
        # counts
        yt = top + 3 * (ph + gap)
        chh = H - 34 - yt
        ECH = ((13, "A", PINK), (14, "B", CYAN))         # edge counts of A and B
        lo = min(min(p[k_] for p in seg) for k_, _, _ in ECH)
        hi = max(max(p[k_] for p in seg) for k_, _, _ in ECH)
        if hi - lo < 4:
            lo, hi = lo - 2, hi + 2
        Yc = lambda v: yt + chh - (v - lo) / (hi - lo) * chh
        c.create_rectangle(x0, yt, x1, yt + chh, fill=PANEL, outline="")
        st = next(v for v in (1, 2, 5, 10, 20, 50, 100, 200, 500) if (hi - lo) / v <= 8)
        for v in range(math.ceil(lo / st) * st, hi + 1, st):
            c.create_line(x0, Yc(v), x1, Yc(v), fill="#8fc9d4", dash=(1, 3))
            c.create_text(x0 - 4, Yc(v), text=str(v), anchor="e", font=(MONO_F, 8), fill=DIM)
        for k_, _, col in ECH:
            line = []
            prev = None
            for p in pts_seg:
                if prev is not None:
                    line += [X(p[0]), Yc(prev)]
                line += [X(p[0]), Yc(p[k_])]
                prev = p[k_]
            c.create_line(*line, fill=col, width=3)
        n2 = 2 * max(1, self.n.get())
        self.neon_text(c, x0 + 6, yt + 10, f"EDGE COUNTS  A / B   (each sensor, any direction; {n2} per turn)",
                       (DISP, 10, "bold"), TXT)
        for j, (k_, nm, col) in enumerate(ECH):
            c.create_text(x1 + 16, yt + 14 + j * 44, anchor="nw", text=f"{nm} {rc[k_]:>6}",
                          font=(DISP, 22, "bold"), fill=col)
        c.create_text(x1 + 16, yt + 104, anchor="nw", font=(MONO_F, 10), fill=TXT,
                      text=f"per turn: {n2} each   A−B {rc[13] - rc[14]:+d}\n"
                           f"AB {rc[4]}{rc[5]}   Home {rc[6]}   X4 {rc[12]}\n"
                           + ("at cursor " if on_cur else ("frozen " if self.frozen else "now "))
                           + f"{tc - t1:+.3f} s")
        if on_cur:
            c.create_line(cx_, 4, cx_, H - 24, fill=TXT, dash=(2, 2))

    def t_right(self):
        return self.view_end if self.frozen else self.now

    def row_at(self, t, rows=None):
        """Status row nearest to time t (binary search, rows are in time order)."""
        rows = self.rows if rows is None else rows
        if not rows:
            return None
        lo, hi = 0, len(rows) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if rows[mid][0] < t:
                lo = mid + 1
            else:
                hi = mid
        if lo > 0 and abs(rows[lo - 1][0] - t) < abs(rows[lo][0] - t):
            lo -= 1
        return rows[lo]

    def readout(self, c, x, t, W):
        """Vertical cursor line + all signals at time t."""
        r_ = self.row_at(t)
        if r_ is None:
            return
        c.create_line(x, 0, x, c.winfo_height(), fill=TXT, dash=(2, 2))
        txt = (f"{t - self.t_right():+.3f} s   A {r_[1]:.2f} V  B {r_[2]:.2f} V  LDR {r_[3]:.2f} V   "
               f"AB {r_[4]}{r_[5]}  H {r_[6]}   X1 {r_[10]}  X2 {r_[11]}  X4 {r_[12]}")
        right = x > W - 470
        c.create_text(x - 6 if right else x + 6, 2, anchor="ne" if right else "nw", text=txt,
                      font=(MONO_F, 9, "bold"), fill=TXT, tags="cursor")
        bb = c.bbox("cursor")
        if bb:
            c.create_rectangle(bb[0] - 2, bb[1] - 1, bb[2] + 2, bb[3] + 1, fill="white", outline=EDGE)
            c.tag_raise("cursor")
        c.dtag("cursor", "cursor")

    def save_view(self):
        if not self.frozen:
            return
        t1 = self.view_end
        t0 = t1 - max(self.WIN_S, CAL_WIN_S) * self.zoom
        os.makedirs(DEBUG_DIR, exist_ok=True)
        base = os.path.join(DEBUG_DIR, "freeze_" + time.strftime("%Y%m%d_%H%M%S"))
        with open(base + "_analog.csv", "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["t_s", "aoA_V", "aoB_V", "ldr_V", "A", "B", "home", "home_thr_V", "A_thr_V", "B_thr_V",
                         "x1", "x2", "x4", "A_edges", "B_edges"])
            for r_ in self.rows:
                if t0 <= r_[0] <= t1:
                    wr.writerow([round(r_[0] - t1, 4)] + [round(v, 3) if isinstance(v, float) else v for v in r_[1:]])
        with open(base + "_edges.csv", "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["t_s", "A", "B", "home"])
            for t, ab, h in self.events:
                if t0 <= t <= t1:
                    wr.writerow([round(t - t1, 6), (ab >> 1) & 1, ab & 1, h])
        self.freeze_lbl.config(text="saved " + os.path.relpath(base, HERE) + "_*.csv")
        self.saved_until = time.time() + 3

    def zero(self):
        self.src.send("Z")
        self.turns = 0
        self.homed = False                               # 0 is now an arbitrary place, not Home
        self.ecnt = [0, 0]

    def toggle_cal(self):
        if self.show_cal.get():
            self.calc.grid()
        else:
            self.calc.grid_remove()

    def dir_changed(self):
        self.sgn = -1 if self.reverse.get() else 1
        self.src.send("D1" if self.reverse.get() else "D0")
        self.thr_save()

    def pri_changed(self):
        self.src.send(f"P{self.pri.get()}")
        self.thr_save()

    # ---------- events ----------
    def mode_changed(self, first=False):
        m = self.mode.get()
        self.src.send(f"M{m}")
        for k, btn in self.mode_btn.items():            # selected: dark text on its neon colour
            btn.config(fg="white" if k == m else COL[k], activeforeground="white")
        if not first:
            n = max(1, self.n.get())
            old = getattr(self, "shown_mode", 4)
            self.banner.config(
                text=f"X{old} → X{m}    {360 / (n * old):.2f}° → {360 / (n * m):.2f}° / count    "
                     f"{n * old} → {n * m} counts / rev",
                bg=LIGHT[m], fg=COL[m])
            self.flash_until = time.time() + 4
        self.shown_mode = m

    def drain(self):
        while True:
            try:
                msg = self.q.get_nowait()
            except queue.Empty:
                break
            t = self.unwrap(msg[1])
            if msg[0] == "E":
                self.events.append((t, msg[2], msg[3]))
                if self.rec:
                    self.rec["events"].append((t, msg[2], msg[3]))
                if msg[2] != self.ab:
                    ch = msg[2] ^ self.ab
                    self.ecnt[0] += 1 if ch & 2 else 0
                    self.ecnt[1] += 1 if ch & 1 else 0
                    d, bad = decode(self.ab, msg[2], self.pri.get())
                    if d[4]:
                        self.last_dir = d[4] * self.sgn
                if msg[3] and not self.h:
                    self.home_flash_until = time.time() + 0.6
                    if self.wiz and self.wiz["base"] is None:
                        self.wiz_home()
                    if self.homing and self.homing["phase"] == "seek":
                        self.homing_found()
                    elif self.home_zero.get() and self.last_dir >= 0:
                        self.homed = True                # passed Home going forward: the Pico zeroed there
                    self.turns += self.last_dir
                self.ab, self.h = msg[2], msg[3]
            else:
                _, _, x1, x2, x4, ab, h, err, homes, _mode, aa, abv, ldr, hmid, amid, bmid = msg
                V = lambda raw: raw * 3.3 / 65535
                row = (t, V(aa), V(abv), V(ldr), (ab >> 1) & 1, ab & 1, h, V(hmid) if hmid else None,
                       V(amid) if amid else None, V(bmid) if bmid else None, x1, x2, x4,
                       self.ecnt[0], self.ecnt[1])
                if self.cal:
                    p = self.cal[-1]
                    for k, ia, ib in (("A", 1, 4), ("B", 2, 5)):
                        if p[ib] != row[ib]:
                            self.flip[k] = (p[ia] + row[ia]) / 2
                self.cal.append(row)
                if self.rec:
                    self.rec["rows"].append(row)
                if self.wiz:
                    self.wiz["raw"].append((t, row[1], row[2], row[3], row[4], row[5], h, x1, x2, x4, err))
                self.c = {1: x1, 2: x2, 4: x4}
                self.ab, self.h, self.err, self.homes = ab, h, err, homes
                self.now = t
                self.hist.append((t, x4))
                self.last_data = time.time()

    def tick(self):
        self.drain()
        if self.head.winfo_width() > 1 and self.head.winfo_width() != getattr(self, "_head_w", 0):
            self.draw_head(4)                            # window resized: header follows
        self.rows = list(self.cal)
        n = max(1, self.n.get())
        m = self.mode.get()
        if time.time() - self.last_data > 3:
            self.status.config(text=f"● {self.src.name}  no data", fg=RED)
        else:
            self.status.config(text=f"● {self.src.name}  connected", fg=GRN)
        if self.wiz:
            self.wiz_banner()
        elif self.homing:
            self.homing_banner()
        elif time.time() > self.flash_until:
            if self.homed:
                self.banner.config(text="", bg=BG)
            else:
                self.banner.config(text=f"Position unknown — HOMING (H): turn {self.dir_words()[0]} until the "
                                        f"Home lamp lights (LDR at {HOME_DEG}°)", bg=BG, fg=YEL)
        on = self.h or time.time() < self.home_flash_until
        self.card["turn"][2].config(text=f"{self.turns}")
        f, t, v, u = self.card["home"]                   # the Home bubble lights up on the tab
        bgc = PINK if on else PANEL
        for w in (f, t, v, u):
            w.config(bg=bgc)
        v.config(text=f"{self.homes}", fg="white" if on else PINK)
        t.config(fg="white" if on else DIM)
        u.config(fg="white" if on else DIM)
        if self.rec:
            self.rec_btn.config(text=f"■  STOP {time.time() - self.rec['t0']:5.1f} s")
        if self.debug.get():
            self.draw_debug()
            if self.frozen and time.time() > getattr(self, "saved_until", 0):
                self.freeze_lbl.config(text=f"FROZEN  {self.view_end - self.now:+.2f} s   "
                                            f"window {self.view_win():.2f} s")
            self.root.after(66, self.tick)
            return
        if self.frozen and self.rows:                    # dial and table at the frozen instant
            r_ = self.row_at(self.view_end)
            live = self.c
            self.c = {1: r_[10], 2: r_[11], 4: r_[12]}
            self.draw_table(n, m)
            self.draw_dial(n, m)
            self.c = live
            if time.time() > getattr(self, "saved_until", 0):
                self.freeze_lbl.config(text=f"FROZEN  {self.view_end - self.now:+.2f} s   "
                                            f"window {self.view_win():.2f} s")
        else:
            self.draw_table(n, m)
            self.draw_dial(n, m)
        self.draw_wave(m)
        if self.show_cal.get():
            self.draw_cal()
        self.root.after(66, self.tick)   # ~15 fps; 25 fps full redraws hung the iGPU

    # ---------- drawing ----------
    def draw_head(self, m):
        c = self.head
        W, _ = self.csize(c, 1000, HEAD_H)
        self._head_w = W
        th = HEADER_THEMES.get(getattr(self, "header", "mor"), HEADER_THEMES["mor"])
        c.config(bg=th["bg"])
        c.delete("all")
        try:                                             # Tk keeps the image only while we hold a reference
            self.logo = tk.PhotoImage(file=LOGO.format(getattr(self, "header", "mor")))
            c.create_image(14, (HEAD_H - 4) // 2, image=self.logo, anchor="w")
        except (tk.TclError, OSError):
            self.neon_text(c, 14, HEAD_H // 2, "ENCODER2000", (DISP, 24, "bold"), th["logo"])
        self.neon_text(c, W - 16, HEAD_H // 2 - 12, "GLITCH PLEASE", (DISP, 13, "bold"), th["title"],
                       anchor="e", ghost=False)
        c.create_text(W - 16, HEAD_H // 2 + 10, text="Emre & Metin & Efe", font=(UI_F, 10),
                      fill=th["sub"], anchor="e")
        c.create_line(0, HEAD_H - 2, W, HEAD_H - 2, fill=EDGE, width=3)

    def draw_table(self, n, m):
        for k in MODES:
            cpr = n * k
            vals = [f"X{k}", f"{self.c[k]}", f"{cpr}", f"{360 / cpr:.2f}°", f"{360 * self.c[k] / cpr:8.2f}°"]
            bg = LIGHT[k] if k == m else PANEL
            for j, lb in enumerate(self.cells[k]):
                lb.config(text=vals[j], bg=bg, font=(DISP, 15 if k == m else 13, "bold"))
        self.big.config(text=f"X{m}  {self.c[m]}  =  {360 * self.c[m] / (n * m):.2f}°", fg=COL[m])
        rpm = 0.0
        if len(self.hist) > 5:
            t1, c1 = self.hist[-1]
            for t0, c0 in self.hist:
                if t1 - t0 < 0.5:
                    break
            if t1 > t0:
                rpm = (c1 - c0) / (4 * n) / (t1 - t0) * 60
        self.card["speed"][2].config(text=f"{rpm:.1f}")
        up, down = self.dir_words()                      # "CCW ↺" / "CW ↻" for counting up / down
        moving = abs(rpm) >= 0.5
        d = (1 if rpm > 0 else -1) if moving else self.last_dir
        self.card["dir"][2].config(text=(up if d > 0 else down).split()[0], fg=GRN if moving else DIM)

    def dial_labels(self, c, cx, cy, R):
        """Dial scale (0 right, 90 top, CCW) and the Home sensor position, drawn on top of everything."""
        for dg in (0, 90, 180, 270):
            t = math.radians(dg)
            if dg != HOME_DEG:
                c.create_text(cx + (R - 30) * math.cos(t), cy - (R - 30) * math.sin(t), text=f"{dg}°",
                              font=(MONO_F, 9, "bold"), fill=TXT)
        th = math.radians(HOME_DEG)
        c.create_text(cx + (R - 30) * math.cos(th), cy - (R - 30) * math.sin(th) - 16,
                      text=f"HOME\n{HOME_DEG}°", font=(DISP, 9, "bold"), fill=YEL, justify="center")

    def draw_dial(self, n, m):
        c = self.dial
        w, h = self.csize(c, DIAL_S, DIAL_S)
        self.clear(c, w, h, frame=False)
        cx, cy = w // 2, h // 2
        R = min(w, h) // 2 - 15
        ang = {k: 360 * self.c[k] / (n * k) for k in MODES}
        # drawn angle glides to the decoder's angle instead of jumping (the number shows the real value)
        if not hasattr(self, "disp"):
            self.disp = dict(ang)
        for k in MODES:
            e = (ang[k] - self.disp[k] + 180) % 360 - 180   # shortest way: Home reset does not spin back
            self.disp[k] = ang[k] if abs(e) < 0.05 else self.disp[k] + 0.45 * e
        shown = self.disp
        a_true = ang[m]
        a = shown[m]
        cpr = n * m
        c.create_oval(cx - R - 6, cy - R - 6, cx + R + 6, cy + R + 6, outline=EDGE, width=2)
        th = math.radians(HOME_DEG)                      # fixed Home sensor (LDR) mark at HOME_DEG
        hx, hy = cx + (R + 1) * math.cos(th), cy - (R + 1) * math.sin(th)
        c.create_rectangle(hx - 9, hy - 14, hx + 5, hy + 14, fill=PINK if self.h else "#9cd5e0", outline=EDGE)
        if self.homing and self.homing["phase"] == "return":   # HOMING: target = 0 deg
            c.create_line(cx + 20 * math.cos(th), cy - 20 * math.sin(th), hx, hy, fill=GRN, width=5, dash=(8, 4))
        if not self.homed:                               # position unknown: no disk, needle at the Home sensor
            rd = R - 20
            c.create_oval(cx - rd, cy - rd, cx + rd, cy + rd, fill=PANEL, outline="#6aa6b4", dash=(4, 4))
            c.create_line(cx, cy, cx + (R - 25) * math.cos(th), cy - (R - 25) * math.sin(th),
                          fill=PINK, width=6, arrow="last", arrowshape=(16, 18, 6))
            c.create_text(cx, cy + 58, text=f"position unknown\nturn {self.dir_words()[0]} to HOME",
                          font=(DISP, 11, "bold"), fill=TXT, justify="center")
            c.create_oval(cx - 38, cy - 20, cx + 38, cy + 20, fill=PANEL, outline=PINK, width=2)
            c.create_text(cx, cy, text="?", font=(DISP, 18, "bold"), fill=PINK)
            return
        if cpr <= 720:                                   # one tick per count of the selected decoder
            for j in range(cpr):
                t = math.radians(HOME_DEG + j * 360 / cpr)
                c.create_line(cx + (R - 11) * math.cos(t), cy - (R - 11) * math.sin(t),
                              cx + R * math.cos(t), cy - R * math.sin(t), fill=COL[m], width=3)
        # the printed disk (paper white with black sectors), turned by the selected decoder
        rd = R - 20
        c.create_oval(cx - rd, cy - rd, cx + rd, cy + rd, fill="white", outline="#6aa6b4")
        for k in range(n):
            c.create_arc(cx - rd, cy - rd, cx + rd, cy + rd, start=HOME_DEG + a + k * 360 / n,
                         extent=180 / n, style="pieslice", fill="#111", outline="")
        for k in MODES:                                  # ghost needles of the other decoders
            if k == m:
                continue
            t = math.radians(HOME_DEG + shown[k])
            c.create_line(cx, cy, cx + (R - 30) * math.cos(t), cy - (R - 30) * math.sin(t),
                          fill=COL[k], width=3, dash=(6, 4))
        if self.wiz and self.wiz["base"]:                # STEP CAL: start mark and target
            a0 = 360 * self.wiz["base"][m] / (n * m)
            tg = a0 + self.cal_steps[self.wiz["i"]]
            for ang_, col_, wd, txt in ((a0, DIM, 2, "START"), (tg, YEL, 5, "TARGET")):
                t = math.radians(HOME_DEG + ang_)
                c.create_line(cx + 20 * math.cos(t), cy - 20 * math.sin(t),
                              cx + (R + 4) * math.cos(t), cy - (R + 4) * math.sin(t),
                              fill=col_, width=wd, dash=(8, 4))
                c.create_text(cx + (R - 52) * math.cos(t), cy - (R - 52) * math.sin(t), text=txt,
                              fill=col_, font=(DISP, 9, "bold"))
        t = math.radians(HOME_DEG + a)
        c.create_line(cx, cy, cx + (R - 25) * math.cos(t), cy - (R - 25) * math.sin(t),
                      fill=COL[m], width=6, arrow="last", arrowshape=(16, 18, 6))
        tid = c.create_text(cx, cy, text=f"{a_true:.1f}°", font=(DISP, 14, "bold"), fill=COL[m])
        x1_, y1_, x2_, y2_ = c.bbox(tid)                 # bubble sized to the text (wide pixel font)
        hw, hh = max(38, (x2_ - x1_) // 2 + 16), max(20, (y2_ - y1_) // 2 + 8)
        c.create_oval(cx - hw, cy - hh, cx + hw, cy + hh, fill=PANEL, outline=COL[m], width=2)
        c.tag_raise(tid)

    # ---------- STEP CAL ----------
    def wiz_start(self):
        if self.wiz:
            return
        self.wiz = dict(i=0, base=None, base_err=0, raw=[], steps=[], t0=time.time(), wrong_side=False)
        self.src.send("R1")                              # the Pico zeroes the counts on the first Home edge
        self.ok_btn.pack(side="left", padx=6)
        self.cancel_btn.pack(side="left", padx=6)
        self.wiz_btn.config(state="disabled")

    def wiz_end(self):
        self.wiz = None
        self.ok_btn.pack_forget()
        self.cancel_btn.pack_forget()
        self.wiz_btn.config(state="normal")
        self.src.send("R1" if self.home_zero.get() else "R0")
        self.banner.config(text="", bg=BG)

    def wiz_cancel(self):
        if self.wiz:
            self.wiz_end()

    def wiz_banner(self):
        w = self.wiz
        i, k = w["i"], len(self.cal_steps)
        sector = 180 / max(1, self.n.get())
        up, down = ("CW ↻", "CCW ↺") if self.reverse.get() else ("CCW ↺", "CW ↻")   # seen from above
        if w["base"] is None:
            txt = (f"STEP CAL:  waiting for HOME …  turn {up} (seen from above) until the Home lamp lights"
                   if not w["wrong_side"] else
                   f"STEP CAL:  Home came in {down} — go back past it and come in {up}")
        else:
            prev, tg = self.cal_steps[i - 1], self.cal_steps[i]
            d = tg - prev
            way = up if d > 0 else down if d < 0 else "(do not move)"
            txt = (f"STEP CAL {i + 1}/{k}:  turn {abs(d):g}° {way}  →  {tg:g}° from Home, then OK"
                   f"   (one sector = {sector:g}°)")
        self.banner.config(text=txt, bg=LIGHT[4], fg=PINK)

    def wiz_home(self):
        """First Home edge: the Pico has just zeroed the counts there -> 0 deg, recorded by itself."""
        w = self.wiz
        if self.last_dir < 0:                            # entered the tab going back: other edge of the tab
            w["wrong_side"] = True
            return
        self.src.send("R0")                              # later Home passes must not zero the counts
        w["base"] = {1: 0, 2: 0, 4: 0}
        w["base_err"] = self.err
        self.wiz_record({1: 0, 2: 0, 4: 0}, rest=list(self.cal)[-2:])
        self.ok_btn.focus_set()

    def wiz_ok(self):
        w = self.wiz
        if not w or not self.cal or w["base"] is None:   # still waiting for Home
            return
        self.wiz_record(dict(self.c), rest=list(self.cal)[-10:])   # last 0.2 s: resting voltages

    def wiz_record(self, cnt, rest):
        w = self.wiz
        va = sum(p[1] for p in rest) / len(rest) if rest else 0.0
        vb = sum(p[2] for p in rest) / len(rest) if rest else 0.0
        n = max(1, self.n.get())
        tg = self.cal_steps[w["i"]]
        row = dict(step=w["i"] + 1, target_deg=tg, t_s=round(time.time() - w["t0"], 2))
        for k in MODES:
            got = cnt[k] - w["base"][k]
            exp = tg * n * k / 360
            row[f"x{k}"] = got
            row[f"exp_x{k}"] = round(exp, 2)
            row[f"err_x{k}"] = round(got - exp, 2)
        row["angle_x4_deg"] = round(360 * row["x4"] / (n * 4), 2)
        row.update(aoA_V=round(va, 3), aoB_V=round(vb, 3), A=(self.ab >> 1) & 1, B=self.ab & 1,
                   home=self.h, missed_edges=self.err - w["base_err"])
        w["steps"].append(row)
        w["i"] += 1
        if w["i"] >= len(self.cal_steps):
            self.wiz_finish()

    def wiz_finish(self):
        w = self.wiz
        n = max(1, self.n.get())
        os.makedirs(CAL_DIR, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        base = os.path.join(CAL_DIR, f"cal_{stamp}")
        with open(base + "_steps.csv", "w", newline="") as f:
            wr = csv.DictWriter(f, fieldnames=list(w["steps"][0]))
            wr.writeheader()
            wr.writerows(w["steps"])
        with open(base + "_raw.csv", "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["t_s", "aoA_V", "aoB_V", "ldr_V", "A", "B", "home", "x1", "x2", "x4", "missed_edges"])
            t0 = w["raw"][0][0] if w["raw"] else 0
            for r_ in w["raw"]:
                wr.writerow([round(r_[0] - t0, 3)] + [round(v, 3) if isinstance(v, float) else v for v in r_[1:]])
        lev = {"A": split_levels([r_[1] for r_ in w["raw"]]), "B": split_levels([r_[2] for r_ in w["raw"]])}
        summary = dict(date=time.strftime("%Y-%m-%d %H:%M:%S"), N=n, steps=list(self.cal_steps),
                       readings=w["steps"], levels=lev,
                       suggested_mV={k: [int(v["lo"] * 1000), int(v["hi"] * 1000)] if v else None
                                     for k, v in lev.items()},
                       thresholds_in_use=self.thr_saved)
        with open(base + ".json", "w") as f:
            json.dump(summary, f, indent=2)
        self.wiz_end()
        self.wiz_report(summary, base)

    def wiz_report(self, s, base):
        top = tk.Toplevel(self.root, bg=BG)
        top.title("STEP CAL result")
        lines = [f"N = {s['N']}   one count: X1 {360 / s['N']:g}°  X2 {180 / s['N']:g}°  X4 {90 / s['N']:g}°", "",
                 "step  target |   X1  exp   |   X2  exp   |   X4  exp   | A V   B V  | missed"]
        for r_ in s["readings"]:
            lines.append(f"{r_['step']:>3} {r_['target_deg']:>7g}° | {r_['x1']:>4} {r_['exp_x1']:>5g} | "
                         f"{r_['x2']:>4} {r_['exp_x2']:>5g} | {r_['x4']:>4} {r_['exp_x4']:>5g} | "
                         f"{r_['aoA_V']:.2f}  {r_['aoB_V']:.2f} | {r_['missed_edges']}")
        bad = [r_ for r_ in s["readings"] if abs(r_["err_x4"]) > 1]
        lines += ["", "X4: all steps within ±1 count" if not bad else
                  f"X4: {len(bad)} step(s) off by more than 1 count (steps {', '.join(str(r_['step']) for r_ in bad)})", ""]
        for k in ("A", "B"):
            v = s["levels"][k]
            if v:
                lines.append(f"{k}: white/black levels {v['low'][0]:.2f}–{v['low'][1]:.2f} V  |  "
                             f"{v['high'][0]:.2f}–{v['high'][1]:.2f} V   gap {v['gap']:.2f} V   "
                             f"-> 0 below {v['lo']:.2f} V, 1 above {v['hi']:.2f} V")
            else:
                lines.append(f"{k}: no clear gap between the two levels (move the sensor, turn more)")
        lines += ["", "saved: " + os.path.relpath(base, HERE) + "_steps.csv / _raw.csv / .json"]
        txt = tk.Text(top, width=92, height=len(lines) + 1, font=(MONO_F, 10), bg=PANEL, fg=TXT, relief="flat")
        txt.insert("1.0", "\n".join(lines))
        txt.config(state="disabled")
        txt.pack(padx=10, pady=10)
        bar = tk.Frame(top, bg=BG)
        bar.pack(pady=(0, 10))
        sug = s["suggested_mV"]
        if sug["A"] and sug["B"]:
            def apply():
                for k, cmd in (("A", "TA"), ("B", "TB")):
                    self.thr[cmd] = list(sug[k])
                    self.thr_auto[cmd].set(False)
                    self.thr_sync_ui(cmd)
                    self.thr_send(cmd)
                self.thr_saved = dict(self.thr_saved or {}, **{"from": os.path.basename(base) + ".json"})
                self.thr_save()
                ap_btn.config(text="APPLIED ✓", state="disabled")
            ap_btn = self.button(bar, "APPLY THRESHOLDS", apply)
            ap_btn.pack(side="left", padx=6)
        self.button(bar, "CLOSE", top.destroy).pack(side="left", padx=6)

    def draw_cal(self):
        """Raw analog signals for setting the pots and the Home threshold (last 6 s, 50 Hz)."""
        c = self.calc
        W, H = self.csize(c, 1000, CAL_H)
        x0, hs = 100, (H - 30) // 3
        self.clear(c, W, H)
        strips = [("A  AO", 1, 4, PINK, "A"), ("B  AO", 2, 5, CYAN, "B"), ("HOME LDR", 3, 6, YEL, "H")]
        if len(self.rows) < 2:
            return
        d = self.rows
        t1 = self.t_right() if self.frozen else d[-1][0]
        win = CAL_WIN_S * self.zoom
        t0 = t1 - win
        X = lambda t: x0 + (t - t0) / win * (W - x0 - 330)
        seg = [p for p in d if t0 <= p[0] <= t1]
        if len(seg) < 2:
            return
        for i, (name, ja, jd, col, key) in enumerate(strips):
            yt = 8 + i * (hs + 8)
            Y = lambda v: yt + hs - v / 3.3 * hs
            c.create_rectangle(x0, yt, X(t1), yt + hs, fill=PANEL, outline="")
            self.neon_text(c, 10, yt + hs / 2, name, HEAD_F, col, ghost=False)
            for ta, tb in high_runs(seg, jd):                   # digital state as shading, one box per run
                c.create_rectangle(X(ta), yt, X(tb), yt + hs, fill="#8ccedb", outline="")
            pts = []
            for p in seg:
                pts += [X(p[0]), Y(p[ja])]
            if len(pts) >= 4:
                c.create_line(*pts, fill=col, width=2)
            vals = [p[ja] for p in seg]
            mn, mx = min(vals), max(vals)
            if key == "H":
                thr = seg[-1][7]
                thr_txt = f"threshold {thr:.2f} V" if thr is not None else "threshold  -"
            else:
                thr = seg[-1][8 if key == "A" else 9]
                if thr is None:
                    thr = self.flip[key]
                thr_txt = f"threshold {thr:.2f} V" if thr is not None else "threshold  -"
            if thr is not None:
                c.create_line(x0, Y(thr), X(t1), Y(thr), fill=TXT, dash=(4, 3))
            c.create_text(X(t1) + 14, yt + 2, anchor="nw", font=(MONO_F, 9), fill=TXT,
                          text=f"now {vals[-1]:.2f} V  min {mn:.2f}  max {mx:.2f}\n"
                               f"contrast x{mx / max(mn, 0.01):.1f}   state = {seg[-1][jd]}\n"
                               f"{thr_txt}   mid {(mn + mx) / 2:.2f} V")
        cx_ = self.cursor.get(c)
        if cx_ is not None and x0 <= cx_ <= X(t1):
            self.readout(c, cx_, t0 + (cx_ - x0) / (X(t1) - x0) * win, W)

    def draw_wave(self, m):
        c = self.wave
        W, H = self.csize(c, 1000, WAVE_H)
        x0 = 80
        self.clear(c, W, H)
        step = (H - 16) // 3
        rows = {"A": 8 + step - 6, "B": 8 + 2 * step - 6, "HOME": 8 + 3 * step - 6}
        hgt = step - 24
        colr = {"A": PINK, "B": CYAN, "HOME": YEL}
        for name, y in rows.items():
            c.create_rectangle(x0, y - hgt - 4, W - 10, y + 4, fill=PANEL, outline="")
            self.neon_text(c, 12, y - hgt / 2, name, HEAD_F, colr[name], ghost=False)
        if self.now is None:
            return
        t_end = self.t_right()
        win = self.WIN_S * self.zoom
        t_beg = t_end - win
        X = lambda t: x0 + (t - t_beg) / win * (W - x0 - 10)
        ev = [e for e in self.events if t_beg <= e[0] <= t_end]
        prev = None                                      # state at the window start
        for e in reversed(self.events):
            if e[0] < t_beg:
                prev = e
                break
        ab0, h0 = (prev[1], prev[2]) if prev else ((ev[0][1], ev[0][2]) if ev else (self.ab, self.h))
        sig = {"A": lambda ab, h: (ab >> 1) & 1, "B": lambda ab, h: ab & 1, "HOME": lambda ab, h: h}
        for name, y in rows.items():
            f = sig[name]
            pts = [X(t_beg), y - hgt * f(ab0, h0)]
            v = f(ab0, h0)
            for t, ab, h in ev:
                nv = f(ab, h)
                if nv != v:
                    x = X(t)
                    pts += [x, y - hgt * v, x, y - hgt * nv]
                    v = nv
            pts += [X(t_end), y - hgt * v]
            c.create_line(*pts, fill=colr[name], width=2)
        # Home row: the raw LDR voltage behind the digital Home state (visible before the threshold is learned)
        yh = rows["HOME"]
        lp = []
        for p in self.rows:
            if t_beg <= p[0] <= t_end:
                lp += [X(p[0]), yh - hgt * min(p[3], 3.3) / 3.3]
        if len(lp) >= 4:
            c.create_line(*lp, fill=DIM, width=1)
        r_end = self.row_at(t_end)
        if r_end and r_end[7] is not None:
            yt = yh - hgt * r_end[7] / 3.3
            c.create_line(x0, yt, W - 10, yt, fill=DIM, dash=(3, 3))
        if r_end:
            c.create_text(W - 14, yh - hgt - 2, anchor="ne", font=(MONO_F, 9), fill=DIM,
                          text=f"LDR {r_end[3]:.2f} V")
        ab_prev = ab0                                    # counted / ignored edges of the selected decoder
        for t, ab, h in ev:
            if ab == ab_prev:
                continue
            d, bad = decode(ab_prev, ab, self.pri.get())
            d = {k: v * self.sgn for k, v in d.items()}
            x = X(t)
            y = rows["A"] if (ab_prev ^ ab) & 2 else rows["B"]
            if bad:
                c.create_text(x, y - hgt - 12, text="✕", fill=RED, font=(DISP, 12, "bold"))
            elif d[m]:
                ytip = y - hgt - 8
                tri = (x, ytip - 10, x - 6, ytip, x + 6, ytip) if d[m] > 0 else (x, ytip, x - 6, ytip - 10, x + 6, ytip - 10)
                c.create_polygon(*tri, fill=COL[m], outline=COL[m])
            else:
                c.create_oval(x - 4, y - hgt - 16, x + 4, y - hgt - 8, outline=DIM)
            ab_prev = ab
        cx_ = self.cursor.get(c)
        if cx_ is not None and x0 <= cx_ <= W - 10:
            self.readout(c, cx_, t_beg + (cx_ - x0) / (W - x0 - 10) * win, W)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--n", type=int, default=4, help="lines (cycles) per revolution")
    ap.add_argument("--log", default=os.path.join(tempfile.gettempdir(), "encoder2000_serial_log.txt"),
                    help="raw serial log ('' = off)")
    ap.add_argument("--cal-steps", default=",".join(str(v) for v in CAL_STEPS),
                    help="STEP CAL targets in degrees from the start, e.g. 0,45,90,45,0")
    ap.add_argument("--header", choices=sorted(HEADER_THEMES), default="mor", help="colour of the header band")
    ap.add_argument("--shot", help=argparse.SUPPRESS)          # test: save canvases as .ps and quit
    args = ap.parse_args()
    q = queue.Queue()
    src = SimSource(q, args.n) if args.sim else SerialSource(args.port, q)
    src.log = None if args.sim else (args.log or None)
    src.q = q
    src.start()
    root = tk.Tk()
    root.configure(bg=BG)
    App.header = args.header
    app = App(root, src, args.n)
    steps = tuple(float(v) for v in args.cal_steps.split(","))
    app.cal_steps = steps if steps[0] == 0 else (0.0,) + steps   # step 1 is always Home = 0 deg
    if args.shot:
        def shot():
            app.dial.postscript(file=args.shot + "_dial.ps", colormode="color")
            app.wave.postscript(file=args.shot + "_wave.ps", colormode="color")
            app.calc.postscript(file=args.shot + "_cal.ps", colormode="color")
            app.head.postscript(file=args.shot + "_head.ps", colormode="color")
            root.destroy()
        def to_x1():
            app.mode.set(1)
            app.mode_changed()
        root.after(5000, to_x1)
        root.after(6500, shot)
    root.mainloop()


if __name__ == "__main__":
    main()
