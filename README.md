# Drums

A standalone electronic drum module. An Arduino Mega reads the drum pads, and
an STM32H747I-DISCO board synthesises the sound and runs a touchscreen
interface. No computer needed.

![Play screen: a drum kit you can tap, with kit, click, record, stop and volume buttons](docs/play.png)

```
drum pads (piezo) --> Arduino Mega --> MIDI, 31250 baud --> STM32H747I-DISCO --> headphones / amp
```

You can play from the pads or by tapping the drums on the screen.

## Features

- 14 drum kits from acoustic to 808, 909, FM and industrial, all synthesised
  on the board, no sample files
- 10 lessons with a backing band: listen first, then play along and get
  a score for your timing
- Looper with 1, 2 or 4 bars and overdubbing
- Metronome with four sounds and its own volume
- Line input for playing along to your own music
- Standby and wake from the touchscreen

## Screens

The interface is in Estonian.

| Menu | Lessons |
|---|---|
| ![Menu](docs/menu.png) | ![Lesson list](docs/lessons.png) |
| **Practice**: play along with live timing feedback | **Looper** |
| ![Practice screen with the pattern grid and score](docs/practice.png) | ![Looper](docs/looper.png) |
| **Metronome** | **Drum kits** |
| ![Metronome](docs/metronome.png) | ![Drum kits](docs/kits.png) |

## Hardware

- STM32H747I-DISCO with its 4" touchscreen
- Arduino Mega 2560
- Piezo drum pads, with rim switches on the dual-zone ones

### Connecting the Mega to the STM32

**The STM32 board's inputs are 3.3 V only and the Mega sends 5 V. The voltage
divider is required.**

```
Mega pin 18 (TX1) ---[ 1k8 ]--+--- D0 (CN6)
                              |
                            [ 3k3 ]
                              |
Mega GND ---------------------+--- GND (CN8)
```

Audio out is CN11 (green jack), line in is CN10 (blue jack).

The pad wiring is in [schematic.md](schematic.md) and [pinout.md](pinout.md).
The MIDI output shown there is for a USB-MIDI cable; with the STM32, use the
divider above instead.

## Files

| File | What it is |
|---|---|
| `stm32/drumpad.c` | The whole firmware: sound, screen, lessons, looper |
| `stm32/st-bsp.patch` | Changes to ST's BSP example project |
| `stm32/gen_kits.py` | Generates the drum kit table |
| `drum_trigger/drum_trigger.ino` | Arduino Mega: pads to MIDI |

## Building

### STM32

You need STM32CubeIDE and ST's STM32CubeH7 package, V1.13.0.

1. Copy `stm32/drumpad.c` into
   `Projects/STM32H747I-DISCO/Examples/BSP/CM7/Src`.
2. In `Projects/STM32H747I-DISCO/Examples/BSP`, apply the patch:

   ```
   git -c core.autocrlf=false apply --whitespace=nowarn <this repo>/stm32/st-bsp.patch
   ```
3. Open the project in the `STM32CubeIDE` folder, build `BSP_CM7` and flash it
   over the ST-LINK USB connector (CN2).

### Arduino

Open `drum_trigger/drum_trigger.ino`, select Arduino Mega 2560 and upload.
`MIDI_OVER_USB` must be 0.
