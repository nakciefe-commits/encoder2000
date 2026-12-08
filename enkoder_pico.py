# enkoder_pico.py  ->  save on the Pico as main.py   (./yukle.sh does it)
# Glitch Please - ME461 - incremental encoder decoder, MicroPython (Pico H / Pico 2 W, same pinout)
#
# Wiring (only the ANALOG outputs are used; the modules' D0 pins and pots are not needed):
#   A    TCRT5000 module #1: A0 -> GP26 / ADC0 (pin 31), GND -> pin 3, VCC -> 3V3 rail
#   B    TCRT5000 module #2: A0 -> GP27 / ADC1 (pin 32), GND -> pin 8, VCC -> 3V3 rail
#   Home bare LDR divider:   3V3 rail -> 10k -> node -> LDR -> AGND (pin 33); node -> GP28 / ADC2 (pin 34)
#   3V3(OUT) (pin 36) -> breadboard + rail
#
# Analog -> digital in software (a Schmitt trigger per channel):
#   A and B: FIXED thresholds per channel (FIX below, from the 7 Dec log: the black level of A and
#   the white level of B wander with the disk height, so the middle of min/max is in the wrong place).
#   Home (and A/B after TA0 / TB0): the darkest and brightest value seen are learned; threshold = their
#   middle, hysteresis band = +-15 % of the range. Before the range is at least MIN_RANGE nothing switches,
#   so pass the Home tab once after power-up.
#   A, B: black = high voltage = 1.   Home: LDR shaded = 1 (HOME_DARK = False: LDR lit = 1).
# The main loop polls the three ADCs as fast as it can (several kHz).
#
# Serial protocol over USB:
#   Pico -> PC  S,<t_us>,<x1>,<x2>,<x4>,<AB>,<H>,<err>,<homes>,<mode>,<aoA>,<aoB>,<ldr>,<hmid>,<amid>,<bmid>
#                 every 20 ms; ao*/ldr raw ADC 0-65535; *mid: learned threshold (0 = not learned yet)
#               E,<t_us>,<AB>,<H>                                       one line per edge (A, B or Home)
#   PC -> Pico  M1 | M2 | M4   decoding used for the position (motor control next week)
#               Z              zero all counters
#               R1 | R0        zero the counters at the Home edge: on / off
#               D1 | D0        reverse the counting direction (same as swapping A and B)
#               HC             forget the learned levels of all three channels
#               HD1 | HD0      Home = LDR shaded (1) or LDR lit (0)
#               F1 | F0        jitter filter on / off
#               P1 | P0        X1/X2 count on the edges of B (P1, default) or A (P0); the other channel
#                              only gives the direction (X4 always uses both)
#               TA<lo>,<hi> | TB<lo>,<hi>   fixed threshold of A / B in mV: goes 1 above hi, 0 below lo
#               TH<lo>,<hi>    same for Home (raw LDR voltage, used while Home = LDR shaded)
#               TA0 | TB0 | TH0   back to the learned (min/max middle) threshold
#
# All three decoders run at the same time on the same edges, so the GUI can compare them:
#   X4: every edge of A and B          -> 4 counts per cycle
#   X2: both edges of the primary channel (B by default, P0 -> A)          -> 2 counts per cycle
#   X1: the primary channel's edge while the other channel is low          -> 1 count  per cycle
# Direction comes from the quadrature state table (forward AB: 00 -> 10 -> 11 -> 01 -> 00).
# Jitter filter (direction hysteresis): a single-count step back against the last direction is
# ignored; a real reversal (2 counts back) is followed.

import sys, select, time
from machine import ADC
from array import array

adc = (ADC(26), ADC(27), ADC(28))      # A, B, Home
HOME_DARK = True
MIN_RANGE = 4000                       # ADC counts between dark and bright before a channel switches
HYST_PCT = 15                          # hysteresis band, % of the range
MV = 65535 / 3300                      # ADC counts per mV
# fixed (low, high) switching levels of A and B in ADC counts; None = learned. From the 7 Dec log:
#   A: white ~0.2 V, black 0.7-2.0 V  -> 0 below 0.33 V, 1 above 0.62 V
#   B: white 0.5-1.55 V, black 2.4-2.9 V -> 0 below 1.75 V, 1 above 2.25 V
#   Home (LDR, shaded = 1): lit ~2.28 V, shaded ~2.8 V -> 0 below 2.45 V, 1 above 2.65 V
#   (the learned middle slid onto the lit level after a flash of extra light and Home stuck at 1)
#   7 Dec 19:35 full turn (sensors further from the disk): A white 1.95-2.2, black 2.4-2.8 V;
#   B white 1.65-1.93, black 2.65-2.9 V -> A 2.22 / 2.38, B 2.05 / 2.45 V
#   7 Dec 20:24 REC after re-mounting A and B: both black 2.8-3.1 V, white 1.35-2.15 V
#   -> A 2.30 / 2.60, B 2.35 / 2.60 V (2 turns: 32/32 clean steps)
FIX = [(int(2300 * MV), int(2600 * MV)), (int(2350 * MV), int(2600 * MV)), (int(2450 * MV), int(2650 * MV))]

# transition table, index = old*4 + new, state = A*2 + B
TAB = array('b', [0] * 16)
for o, n in ((0, 2), (2, 3), (3, 1), (1, 0)):
    TAB[o * 4 + n] = 1
    TAB[n * 4 + o] = -1

mn = array('H', [65535, 65535, 65535])  # learned darkest / brightest per channel (Home inverted if lit = 1)
mx = array('H', [0, 0, 0])
bit = array('B', [0, 0, 0])             # digital state per channel
last = array('H', [0, 0, 0])            # last raw reading per channel

raw = array('i', [0, 0, 0])             # raw counts X1, X2, X4
out = array('i', [0, 0, 0])             # filtered counts
dr = array('b', [0, 0, 0])              # last direction of each filtered count
filt_on = True
sgn = 1
err = 0                                 # invalid transitions (A and B changed together = a missed edge)
homes = 0
home_zero = True
mode = 4
st = 0                                  # AB state
pri = 1                                 # primary channel for X1/X2: 1 = B, 0 = A

SIZE = 1024                             # edge event ring buffer (for the GUI waveform)
MASK = SIZE - 1
ev_t = array('I', [0] * SIZE)
ev_s = array('B', [0] * SIZE)
wi = 0


def filt(i):
    r = raw[i]
    o = out[i]
    if r > o:
        if dr[i] >= 0:
            out[i] = r
            dr[i] = 1
        elif r - o >= 2:
            out[i] = r - 1
            dr[i] = 1
    elif r < o:
        if dr[i] <= 0:
            out[i] = r
            dr[i] = -1
        elif o - r >= 2:
            out[i] = r + 1
            dr[i] = -1


def zero_all():
    for i in range(3):
        raw[i] = 0
        out[i] = 0
        dr[i] = 0


def counts():
    return (out[0], out[1], out[2]) if filt_on else (raw[0], raw[1], raw[2])


def log_event():
    global wi
    i = wi & MASK
    ev_t[i] = time.ticks_us()
    ev_s[i] = st | (bit[2] << 2)
    wi += 1


def schmitt(i, v):
    """Software Schmitt trigger: True if channel i changed state."""
    f = FIX[i] if (i < 2 or HOME_DARK) else None    # fixed Home levels are for "shaded = 1"
    if f:
        if bit[i] == 0 and v > f[1]:
            bit[i] = 1
            return True
        if bit[i] == 1 and v < f[0]:
            bit[i] = 0
            return True
        return False
    if v < mn[i]:
        mn[i] = v
    if v > mx[i]:
        mx[i] = v
    rng = mx[i] - mn[i]
    if rng < MIN_RANGE:
        return False
    mid = (mx[i] + mn[i]) >> 1
    band = (rng * HYST_PCT) // 100
    if bit[i] == 0 and v > mid + band:
        bit[i] = 1
        return True
    if bit[i] == 1 and v < mid - band:
        bit[i] = 0
        return True
    return False


def step_ab(new):
    global st, err
    old = st
    d = TAB[old * 4 + new] * sgn
    if d == 0:
        err += 1
    else:
        raw[2] += d
        filt(2)
        pm, om = (1, 2) if pri else (2, 1)   # bit of the primary / other channel (A = 2, B = 1)
        if (old ^ new) & pm:             # primary changed -> X2 edge
            raw[1] += d
            filt(1)
            if not ((old | new) & om):   # ... with the other channel low -> X1 edge
                raw[0] += d
                filt(0)
    st = new
    log_event()


def threshold(i):
    if FIX[i] and not (i == 2 and not HOME_DARK):
        return (FIX[i][0] + FIX[i][1]) >> 1
    if mx[i] - mn[i] < MIN_RANGE:
        return 0
    m = (mx[i] + mn[i]) >> 1
    return 65535 - m if (i == 2 and not HOME_DARK) else m


def command(c):
    global mode, err, homes, home_zero, sgn, HOME_DARK, filt_on, pri
    if c in ("M1", "M2", "M4"):
        mode = int(c[1])
    elif c == "Z":
        zero_all()
        err = homes = 0
    elif c == "R1":
        home_zero = True
    elif c == "R0":
        home_zero = False
    elif c in ("D1", "D0"):
        sgn = -1 if c == "D1" else 1
    elif c in ("P1", "P0"):
        pri = 1 if c == "P1" else 0
        zero_all()
    elif c in ("F1", "F0"):
        filt_on = c == "F1"
        for i in range(3):               # restart the filter from the raw count
            out[i] = raw[i]
            dr[i] = 0
    elif c[:2] in ("TA", "TB", "TH"):
        k = "ABH".index(c[1])
        try:
            lo, hi = (int(x) for x in c[2:].split(","))
            FIX[k] = (int(lo * MV), int(hi * MV)) if 0 < lo < hi < 3300 else None
        except ValueError:
            FIX[k] = None                # "TA0" -> learned threshold
        mn[k] = 65535
        mx[k] = 0
    elif c == "HC":                      # forget all learned levels
        for i in range(3):
            mn[i] = 65535
            mx[i] = 0
    elif c in ("HD1", "HD0"):
        HOME_DARK = c == "HD1"
        mn[2] = 65535
        mx[2] = 0
        bit[2] = 0


poll = select.poll()
poll.register(sys.stdin, select.POLLIN)
buf = ""
ri = 0
nxt = time.ticks_ms()

while True:
    # sample A, B, Home and turn them into bits
    va = adc[0].read_u16()
    vb = adc[1].read_u16()
    vh = adc[2].read_u16()
    last[0] = va
    last[1] = vb
    last[2] = vh
    ca = schmitt(0, va)
    cb = schmitt(1, vb)
    if ca or cb:
        new = (bit[0] << 1) | bit[1]
        if new != st:
            step_ab(new)
    if schmitt(2, vh if HOME_DARK else 65535 - vh):
        if bit[2]:                       # entering the Home tab
            homes += 1
            if home_zero:
                zero_all()
        log_event()

    # commands from the PC
    while poll.poll(0):
        ch = sys.stdin.read(1)
        if not ch:
            break
        if ch == "\n" or ch == "\r":
            if buf:
                command(buf.strip())
                buf = ""
        else:
            buf += ch

    # edge events
    n = 0
    while ri != wi and n < 20:
        if wi - ri > SIZE:               # PC too slow: drop the oldest
            ri = wi - SIZE
        i = ri & MASK
        print("E,%d,%d,%d" % (ev_t[i], ev_s[i] & 3, ev_s[i] >> 2))
        ri += 1
        n += 1

    # status every 20 ms
    if time.ticks_diff(time.ticks_ms(), nxt) >= 0:
        nxt = time.ticks_add(nxt, 20)
        a, b, c = counts()
        print("S,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d" % (
            time.ticks_us(), a, b, c, st, bit[2], err, homes, mode,
            last[0], last[1], last[2], threshold(2), threshold(0), threshold(1)))
