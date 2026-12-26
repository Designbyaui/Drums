# Drum trigger hardware

Arduino Mega2560, piezo pads on a DB25 loom, MIDI out to a USB-MIDI cable.
Pin numbering of the loom is in [pinout.md](pinout.md).

## Signal chain

```
  piezo pad ──> DB25 ──> front end ──> Mega analog in
                                           │
                                           v
                              pin 18 (TX1), MIDI 31250 baud
                                           │
                                           v
                          CJS1039B USB-MIDI cable ──> PC
                                           │
                                           v
                       midi_play.ps1 ──> VirtualMIDISynth ──> speakers
```

## MIDI output front end

Not the standard MIDI circuit. The CJS1039B cable has no optocoupler and
leaves the DIN shield unconnected, so its input is a plain ground-referenced
UART line. See the header of `midi_out_test/midi_out_test.ino`.

```
  Mega pin 18 ──[220R]── DIN pin 5      data
  Mega GND ─────────────  DIN pin 4     ground reference, NOT pin 2
                          DIN pin 2     unconnected, dead inside this cable
```

Use the DIN plug whose pins 4-5 read as a diode on a meter. The labels on
these cables describe which socket on your gear to plug into, so they read
backwards.

## Piezo front end -- one per zone

```
        DB25 tip/ring                         Mega
             │
  piezo + ───┼──────────────[2k2]──────────── An
             │
             ├──[ 1M ]──┐
             │          │
             ├───|◄|────┤        5V1 zener, band (cathode) toward the piezo
             │          │
  piezo - ───┴──────────┴──────────────────── GND
        DB25 sleeve
```

| Part | Value | Why |
|---|---|---|
| Parallel resistor | 1M | bleeds the piezo charge so it returns to zero between hits, and damps ringing. Lower values reduce sensitivity and shorten decay. |
| Zener | 4V7 or 5V1 | a struck piezo swings tens of volts. Clamps positive at the zener voltage; conducting forward, it also clamps negative at ~−0.7 V. See the matching note below. |
| Series resistor | 2k2 | −0.7 V is past the AVR's −0.5 V absolute maximum, so this limits current into the internal protection diodes. Keep it low: the firmware runs the ADC at prescaler 16, and a high source impedance starves the sample-and-hold. |

**One piezo per pad, eight in total.** Either zener voltage works; 4V7 and
5V1 are interchangeable here, since `PEAK_MAX` of 850 is about 4.15 V on a
5 V reference and neither clamps below that in normal playing.

## Rim switches -- no front end

The dual-zone pads do **not** have a second piezo. Each has one piezo for
the whole pad plus a **membrane switch under the rim**. The switch
generates nothing: it says *where* the pad was struck, while the piezo says
*how hard*.

```
  DB25 ring ──── D2x        pinMode(pin, INPUT_PULLUP)
  DB25 sleeve ── GND
```

No 1M, no zener, no series resistor. Open reads HIGH, closed shorts to
ground and reads LOW.

| Pad | Colour | DB25 ring | Mega |
|---|---|---:|---|
| Tom 1 | blue | 25 | **D23** |
| Tom 3 | green | 22 | **D24** |
| Snare | grey | 8 | **D25** |
| Tom 2 | white | 11 | **D26** |

### How this was found, and why it matters

The first version of this build treated the rims as piezos, with the same
1M-and-zener front end as the heads, and compared the two magnitudes to
decide which zone was struck. That can never work, for a reason worth
recording: **with a 1M to ground on the input, an open switch reads 0 V and
a closed switch shorts to ground and also reads 0 V.** The circuit is blind
to a switch by construction.

Measured before the cause was understood, the "rim" inputs read 4-13% of
the head on every pad — *even when the rim was struck*:

```
Tom1:  head 258  rim 11        Tom2:  head 380  rim 51
Tom3:  head 334  rim 21        Snare: head 506  rim 24
```

That is crosstalk through the shell, not a sensor. The giveaway was that
the ratio never inverted no matter where the pad was hit.

A5, A9, A11 and A13 were freed when the rims moved to digital pins.

## Channel map

Pin assignments match the `pads[]` table in
`drum_trigger/drum_trigger.ino`.

The loom is colour-coded per pad: all of a pad's conductors share one
colour, so the colour tells you the pad and the DB25 pin tells you which
conductor.

| Pad | Colour | Piezo pin | Rim sw pin | DB25 tip / ring / sleeve | Head note | Rim note |
|---|---|---|---|---|---:|---:|
| Kick  | brown  | A0  | —   | 2 / — / 15 | 36 Bass Drum | — |
| Hi-hat | red   | A1  | —   | 1 / — / 14 | 42 closed, 46 open | — |
| Crash | yellow | A2  | —   | 6 / — / 7  | 49 Crash | — |
| Ride  | violet | A3  | —   | 17 / — / 18 | 51 Ride | — |
| Tom 3 | green  | A4  | D24 | 9 / 22 / 10 | 43 High Floor | 41 Low Floor |
| Tom 1 | blue   | A8  | D23 | 12 / 25 / 13 | 48 Hi-Mid | 50 High Tom |
| Tom 2 | white  | A10 | D26 | 23 / 11 / 24 | 47 Low-Mid | 45 Low Tom |
| Snare | grey   | A12 | D25 | 20 / 8 / 21 | 38 Snare | 37 Side Stick |
| HH Ctrl | orange | A6 (signal) | — | 3 / 16 / 4 | 44 + CC#4 | — |

The pedal also needs **+5 V on DB25 pin 16**, supplied from **D22** — it is
an active sensor, not a passive contact. See below.

8 piezo inputs, 4 rim switches, 1 pedal. **A5, A7, A9, A11, A13, A14 and
A15 are spare** — far more headroom than the original twelve-analog-input
plan needed, because the rims turned out to be switches.

Tom rim notes are a choice, not a standard: General MIDI has no tom rim
sounds, so each rim borrows the neighbouring tom's note to stay distinct.
Change them to taste.

### Hi-hat control pedal

Not a piezo and not a switch: an **optical sensor**, an IR emitter and
detector that needs power and returns a continuous position. Three
conductors, no front-end components.

```
  DB25 pin 3  (tip)    ──── A6        signal
  DB25 pin 16 (ring)   ──── +5V
  DB25 pin 4  (sleeve) ──── GND
```

It is deliberately outside `pads[]` — a trigger table would read pedal
position as a stream of drum hits. The firmware uses it three ways:

- **hi-hat strikes** pick note 42 (closed) or 46 (open) from its position
- **crossing into closed** fires note 44 on its own, the pedal chick
- **the position itself** goes out as CC#4, so a soundfont that supports it
  can do half-open hats

Two switch points with a gap between them (`HAT_CLOSE_AT` / `HAT_OPEN_AT`)
rather than one, so the hats cannot chatter on the noise at the boundary.

**Why this took so long to find.** The sheet listed only pins 3 and 4, so
the pedal was wired as a switch: pin 3 to a pull-up input, pin 4 to ground.
Signal and ground were actually correct — what was missing was the supply
on pin 16, blank on the sheet. With the IR emitter unpowered the detector
sat at a fixed 4.6 kΩ to ground at every position, which a pull-up input
reads as a permanent, convincing "closed". Nothing was ever faulty.

**Calibration.** The raw ADC range is unknown until measured, so set
`HAT_RAW_MIN` (pedal up) and `HAT_RAW_MAX` (pedal down) from the CC#4
values `midi_play.ps1` prints while you work the pedal. If pressing makes
the number fall rather than rise, set `HAT_INVERT` true — do not rewire.

## Bill of materials

**Eight piezo channels**, one of each per channel. The rim switches and the
pedal need no components at all.

| Qty | Part | Notes |
|---:|---|---|
| 8 | 1 MΩ resistor, 1/4 W | parallel bleed/damping |
| 8 | 4V7 or 5V1 zener | input clamp; either works |
| 8 | 2.2 kΩ resistor, 1/4 W | series protection |

Half of what the original plan called for, because four of the twelve
"zones" turned out to be switches rather than piezos.

Not costed here because quantity depends on your build: DB25 female
connector, 5-pin DIN socket, perfboard or a shield, and hookup wire.

### Damping the ringing

Measurements showed peaks arriving as late as 5900 µs after the strike —
that is the pad ringing, not the hit, and it is the only reason `SCAN_MS`
has to be 7 ms rather than 3. Every millisecond of that window is latency.

**Mechanical:** foam or neoprene pressed over each piezo. Simplest if the
pads can take it.

**Electrical, if they cannot:** the 1M is itself the damping element. With
the piezo's ~15 nF it forms a ~15 ms time constant, so the voltage
integrates the mechanical envelope instead of following it — which is
exactly why the peak arrives 5 ms late. **Dropping it to 220 kΩ** gives
~3 ms and pulls the peak early.

The cost is amplitude, so `PEAK_MAX` and `THRESHOLD` come down with it.
There is room: hits currently reach 500-750 of 1023. Change one channel
first, check the `peak@` figures in the diagnostics, then do the rest.
