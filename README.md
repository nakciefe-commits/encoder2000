# ENCODER2000 — Glitch Please (Emre, Metin, Efe)

ME461, Week 8 assignment: an incremental encoder with three channels (A, B, Home) that sends its data
from a microcontroller to a GUI on the PC, where you can switch between X1, X2 and X4 decoding and
actually see what changes.

We did not have a 3D printer, so the encoder is a paper disk that we turn by hand. The microcontroller
is a Raspberry Pi Pico H running MicroPython, and the PC side is a Python/Tkinter program we call
"the panel".

![The makeshift encoder](docs/setup.jpg)

*This panel was designed for this makeshift encoder: a copy-paper box, cardboard, tape and hot glue,
two TCRT5000 sensors and an LDR, wired to a Pico H on the breadboard. The laptop is running the panel.*

## What is in this folder

| File | What it is |
|---|---|
| `enkoder_pico.py` | MicroPython code for the Pico. Save it on the Pico as `main.py`. |
| `enkoder_gui.py` | The panel (PC side). |
| `calibration/last_thresholds.json` | The thresholds we tuned on our disk. The panel sends them to the Pico when it starts. |
| `assets/` | The ENCODER2000 logo for the header (two colour versions). |
| `fonts/` | Monocraft, the font the panel uses, with its licence (`OFL-Monocraft.txt`). |
| `docs/setup.jpg`, `docs/panel.jpg` | A photo of our encoder and a screenshot of the panel. |

## The hardware

- **Disk:** Ø200 mm, printed with a laser printer. It has 4 black and 4 white sectors of 45°, so N = 4
  cycles per turn. We used a laser printer on purpose because toner absorbs infrared and the sensors
  are infrared.
- **A and B:** two TCRT5000 reflective sensor modules on the same track, 22.5° apart (a quarter of a
  cycle). We only use their analog outputs: A on GP26 (ADC0), B on GP27 (ADC1).
- **Home:** a tab sticking out of the disk edge that shades an LDR once per turn. The LDR sits in a
  divider with a 10 kΩ resistor, read on GP28 (ADC2).
- Everything runs from the Pico's 3V3 pin.

All three channels go into ADC pins, not digital pins. Turning the voltages into 0/1 is done in
software, because that let us move the thresholds while testing (see "What went wrong").

## Running it

**Pico:** open `enkoder_pico.py` in Thonny and save it on the Pico as `main.py`, or from a terminal:

```bash
mpremote cp enkoder_pico.py :main.py + reset
```

**PC:** you need Python 3 with Tkinter and `pyserial`.

```bash
pip install pyserial
python3 enkoder_gui.py            # finds the Pico by itself
python3 enkoder_gui.py --sim      # no hardware: a simulated disk turning back and forth
python3 enkoder_gui.py --port /dev/ttyACM0
```

On Linux with `uv` you can also just run `./enkoder_gui.py`. It asks uv for the system Python on
purpose: the Python that uv downloads by itself comes with a Tk that can only use old X fonts, and the
panel then looks wrong.

Other options: `--n 4` (cycles per turn, only used to turn counts into degrees) and
`--header lacivert` (navy header band instead of purple).

## What the panel does

![The panel](docs/panel.jpg)

### Main view

- **X1 / X2 / X4 buttons.** They choose the decoding. When you switch, a banner shows how the
  resolution changes (for our disk: 90°, 45° and 22.5° per count).
- **Table.** All three decoders run at the same time on the same edges, so the table shows the
  counts, counts per turn, resolution and angle of X1, X2 and X4 side by side. The selected one is
  highlighted, and the big line under the table shows its angle.
- **Dial.** It draws the actual disk pattern and turns it with the selected decoder, with one tick
  mark per count, plus thin dashed needles for the other two decoders. With X1 the disk jumps 90° at
  a time, with X4 it moves almost smoothly. That is the clearest way we found to show the difference.
- **Cards.** Speed in rpm, number of turns, how many times we passed Home (the card lights up pink
  while the disk is on Home), and the turning direction (CW or CCW, seen from above).
- **Waveforms.** The A, B and Home signals of the last few seconds. Above every edge there is a
  marker: a filled triangle if the selected decoder counted that edge (pointing up or down for the
  direction), a hollow circle if it ignored it. Switching from X4 to X1 and watching the triangles
  disappear explains the three methods better than any text.
- **Analog strip.** The raw sensor voltages with their thresholds, so you can see why a 0 or 1 was
  decided.

The bar above the analog strip has the less used settings: reverse the counting direction, the jitter
filter, Home polarity, and STEP CAL. STEP CAL is a guided check: it waits for Home, then asks you to
turn to 45°, 90°, back to 45°, and so on, and after each OK it writes down the counts against the
expected ones.

**Homing.** When the panel starts it does not know where the disk is, so the dial shows a "?" and an
arrow pointing at the Home sensor. Once the disk passes Home in the counting direction, the Pico zeroes
the counters there and the dial starts showing the real angle. Pressing H starts a homing run: first
turn until Home, then the panel tells you how many degrees to turn back to exactly 0. Next week, when
the disk gets a motor, the motor will do these two steps.

### DEBUG view

Tick DEBUG and the panel switches to a screen made for tuning the sensors:

- The A, B and Home voltages with a volt scale. The two dashed lines on each plot are the thresholds:
  the signal becomes 1 above the upper one and 0 below the lower one (a Schmitt trigger in software).
  You can drag the lines with the mouse or type the values in the boxes next to each plot. Changes go
  to the Pico immediately and are saved.
- Edge counts of A and B. Each sensor should switch 2N = 8 times per turn. If one of them falls behind
  or runs ahead, that sensor is misreading.
- FREEZE (or F) stops the plots while the data keeps coming. With the mouse wheel or the arrow keys you
  scroll back in time, Ctrl+wheel zooms, and the cursor shows every value at that instant. SAVE writes
  the visible window to a CSV.
- REC records everything (50 Hz voltages and every edge) until you press it again.
- Zero at Home and a button to go back to the default thresholds.

## How the decoding works

The Pico reads the three ADCs in a loop several thousand times a second and passes every value through
its own Schmitt trigger. The A/B state then goes through a quadrature state table
(forward: 00 → 10 → 11 → 01 → 00):

- **X4:** every edge of A and B → 4N counts per turn.
- **X2:** both edges of B → 2N counts per turn.
- **X1:** the edge of B while A is low → N counts per turn.

The direction always comes from the state table, so A decides which way we turn, and in X1/X2 B
decides when we count. A transition where A and B change together is impossible in a real quadrature
signal, so it is counted as a missed edge. There is also a small jitter filter: a single count backwards
right after moving forwards is ignored, a real reversal of two counts is followed. This stops the
number from flickering when the disk stops right on an edge.

The Pico sends two kinds of lines over USB: an edge line (time, A, B, Home) for every edge, and a status
line every 20 ms (counts, raw voltages, thresholds). The panel draws the waveforms from the edge lines,
so they have microsecond timing even though the voltages are only sampled at 50 Hz for display.

## What went wrong (and what we changed because of it)

- **X4 sometimes counted backwards.** At first the thresholds were the middle of the darkest and
  brightest value the sensor had ever seen. One bright moment moved that middle, B started to flicker
  when the disk stopped, and the decoder read the flicker as turning back. X1 and X2 looked fine at
  that point, because at that time they only used A's edges. Since then every channel has fixed
  thresholds with hysteresis that we set from recordings.
- **The sensor height matters more than anything else.** TCRT5000 outputs change a lot with distance.
  When one module was a few millimetres higher, its white level moved from 0.2 V to about 2 V and no
  threshold could fix it. We had to move it back. In the next recording of two full turns, all 32 X4
  steps came out clean, all in the same direction.
- **The LDR is slow.** If the Home tab passes quickly, the LDR does not get dark enough and Home is
  missed. For the motor next week we will need a faster sensor there, or a wider tab.
- **Too many canvas items froze the computer.** Drawing one rectangle per sample (hundreds per frame)
  locked up the laptop's GPU. Now every stretch of the signal is a single rectangle.

## Why it looks like this

We wanted the panel to look like something we made, not like a default Tkinter window.

- **Colours.** Neon pink on pale turquoise comes from "Don't Get Caught", the webcam game we made
  earlier in this course, so our projects look like they belong together. Every decoder keeps one
  colour everywhere (X1 green, X2 teal, X4 pink): the buttons, the table rows, the needles and the edge
  markers. That way you can follow one decoder around the screen without reading any labels.
- **Font.** Everything is in Monocraft, a pixel font based on Minecraft. A measuring instrument with
  big blocky digits felt right, and it fits a group called Glitch Please. Since it is monospaced, the
  numbers do not jump around while they change.
- **The logo.** "ENCODER2000" is a joke about late-90s product names that ended in 2000. It is written
  in a rough brush font and tilted a little, like a sticker. The free version of the brush font has no digits, so the "2"
  comes from a marker font that we roughened and slanted to match. It sits on a dark purple band. We
  tried a few colours and dark purple with pink was the one where the logo stood out most.
- **The dial shows the real disk.** Instead of an abstract gauge, the dial draws the same black and
  white sectors that are printed on our disk, so what you see turning on the screen is exactly what
  the sensors see.
- **Small details.** Faint horizontal lines in the background like an old TV, and the Home card that
  lights up when the disk is on Home, so you notice it from across the room during the demo.

## Credits

- Monocraft font: Idrees Hassan, SIL Open Font License.
- Permanent Marker font (the "2" in the logo): Font Diner, Apache License 2.0.
- Benz Lokaly font (the letters of the logo): Denustudios, free for personal use. It is only baked
  into the logo images and the font file is not included.

Group Glitch Please: Emre, Metin, Efe. ME461, Fall 2026, METU.
