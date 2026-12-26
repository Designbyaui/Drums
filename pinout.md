# Drum trigger loom pinout

Transcribed from the handwritten sheet, with wire colours added. 25
positions, consistent with a DB25 connector.

Connection numbering is **positional** — which contact of that pad's TRS
plug — not semantic. For the drum pads:

- **1** = tip, the pad's piezo
- **2** = ring, the **rim switch** (dual-zone pads only)
- **3** = sleeve, ground

Every dual-zone pad (snare, all three toms) has a `2`; the single-zone ones
(kick, hi-hat, crash, ride) do not.

**The ring is a switch, not a second piezo.** Each dual-zone pad has one
piezo for the whole pad and a membrane switch under the rim: the piezo
gives velocity, the switch says which zone was struck. It needs no front
end — just a digital pin with the internal pull-up. This was established by
measurement, not assumption; see schematic.md for how, and why a
1M-to-ground front end on that conductor cannot detect a switch at all.

**The hi-hat control pedal is the exception.** It is not a piezo but an
optical sensor needing power, and its contacts carry different roles,
confirmed by measurement:

| Contact | DB25 | Role |
|---|---:|---|
| 1, tip | 3 | **signal** |
| 2, ring | 16 | **+5 V** |
| 3, sleeve | 4 | **GND** |

The original sheet left pin 16 blank and listed only `HH CTRL -1` and `-3`,
which is why the pedal looked like a two-wire switch for so long. It never
was. Signal and ground were in fact wired correctly from the start; what
was missing was the supply on pin 16, so the IR emitter never lit and the
detector sat at a fixed 4.6 kΩ to ground at every pedal position.

**The loom is colour-coded per pad, not per function.** All of a pad's
conductors share one colour, so colour identifies the pad and the `1/2/3`
number identifies the zone within it.

## By pin

| Pin | Pad | Conn | Colour |
|----:|-----|-----:|--------|
|  1 | Hi-hat  | 1 | red |
|  2 | Kick    | 1 | brown |
|  3 | HH Ctrl | 1 (tip) | orange |
|  4 | HH Ctrl | 3 (sleeve) | orange |
|  5 | *(blank)* | | |
|  6 | Crash   | 1 | yellow |
|  7 | Crash   | 3 | yellow |
|  8 | Snare   | 2 | grey † |
|  9 | Tom 3   | 1 | green |
| 10 | Tom 3   | 3 | green |
| 11 | Tom 2   | 2 | white † |
| 12 | Tom 1   | 1 | blue |
| 13 | Tom 1   | 3 | blue |
| 14 | Hi-hat  | 3 | red |
| 15 | Kick    | 3 | brown |
| 16 | HH Ctrl | 2 (ring) | ? ‡ |
| 17 | Ride    | 1 | violet |
| 18 | Ride    | 3 | violet |
| 19 | *(blank)* | | |
| 20 | Snare   | 1 | grey |
| 21 | Snare   | 3 | grey |
| 22 | Tom 3   | 2 | green † |
| 23 | Tom 2   | 1 | white |
| 24 | Tom 2   | 3 | white |
| 25 | Tom 1   | 2 | blue † |

† Not individually reported — inferred from the per-pad colour pattern,
which held for every pin that was checked. All four are the `2` (ring)
conductors, i.e. the rim switches. All four are now wired and working, so
the inference was correct in practice even though the colours were never
confirmed by eye.

‡ Pin 16's colour is unresolved. It was first reported violet, then
withdrawn when 16 was thought to be blank. By the per-pad pattern it should
be orange like the rest of HH Ctrl; violet belongs to the ride. Worth a
quick look, since it is the only conductor whose colour contradicts its
pad.

## By pad

| Pad | Colour | 1 tip | 2 ring | 3 sleeve | Mega piezo | Mega rim sw |
|---------|--------|------:|-------:|---------:|---|---|
| Kick    | brown  |  2 |  — | 15 | A0  | — |
| Snare   | grey   | 20 |  8 | 21 | A12 | D25 |
| Tom 1   | blue   | 12 | 25 | 13 | A8  | D23 |
| Tom 2   | white  | 23 | 11 | 24 | A10 | D26 |
| Tom 3   | green  |  9 | 22 | 10 | A4  | D24 |
| Hi-hat  | red    |  1 |  — | 14 | A1  | — |
| HH Ctrl | orange |  3 | 16 |  4 | A6 signal, D22 supply | — |
| Crash   | yellow |  6 |  — |  7 | A2  | — |
| Ride    | violet | 17 |  — | 18 |

HH Ctrl's three columns are +5 V / signal / GND rather than tip / ring /
sleeve piezo roles — see the table above.

Nine pads, nine colours, no repeats — so a wire's colour alone tells you
which pad it belongs to.

## Unverified

Pins 8 and 9 were the least legible on the original sheet; the leading
digits are ambiguous at the photographed angle. The by-pad grouping works
out cleanly with them as transcribed, but confirm against the paper before
cutting anything.

Pins 5 and 19 are blank — no pad assigned. Pin 16 was blank on the sheet
but turned out to be the hi-hat pedal's signal conductor.
