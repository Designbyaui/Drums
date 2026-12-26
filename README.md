# Trummimoodul

Iseseisev elektrooniline trummimoodul: Arduino Mega loeb trummipadjad,
STM32H747I-DISCO teeb heli ja näitab puuteekraani.

![Ekraan](stm32/ekraan.png)

```
padjad (piezo) -> Arduino Mega -> MIDI 31250 -> STM32H747I-DISCO -> kõrvaklapid / võimendi
```

- 14 trummikomplekti, kõik helid sünteesitakse plaadil
- 10 õppetundi koos taustabändi ja hindamisega
- looper ja metronoom (4 heli, oma helitugevus)
- eestikeelne puuteekraan, puhkerežiim

## Failid

| Fail | Sisu |
|---|---|
| `stm32/drumpad.c` | kogu püsivara: heli, ekraan, tunnid, looper |
| `stm32/st-bsp.patch` | muudatused ST näidisprojektis |
| `stm32/gen_kits.py` | genereerib komplektide tabeli |
| `drum_trigger/drum_trigger.ino` | Arduino Mega: padjad -> MIDI |
| `schematic.md`, `pinout.md` | patjade ühendused (inglise keeles) |

## Ühendus Mega ja STM32 vahel

**STM32 plaadi sisendid taluvad 3,3 V, mitte 5 V. Pingejagur on kohustuslik.**

```
Mega pin 18 (TX1) ---[ 1k8 ]--+--- D0 (CN6)
                              |
                            [ 3k3 ]
                              |
Mega GND ---------------------+--- GND (CN8)
```

Heli väljund on CN11 (roheline), muusika sisend CN10 (sinine).

`schematic.md` kirjeldab USB-MIDI kaabliga varianti; STM32 puhul kehtib
ülalolev ühendus.

## STM32 ehitamine

Vaja on STM32CubeIDE-d ja ST paketti STM32CubeH7 V1.13.0.

1. Kopeeri `stm32/drumpad.c` kausta
   `Projects/STM32H747I-DISCO/Examples/BSP/CM7/Src`.
2. Rakenda paik kaustas `Projects/STM32H747I-DISCO/Examples/BSP`:

   ```
   git -c core.autocrlf=false apply --whitespace=nowarn <repo>/stm32/st-bsp.patch
   ```
3. Ava `STM32CubeIDE` projekt, ehita `BSP_CM7` ja lae plaadile
   (ST-LINK, USB-pesa CN2).

## Arduino

Ava `drum_trigger/drum_trigger.ino`, vali plaadiks Arduino Mega 2560 ja lae
üles. `MIDI_OVER_USB` peab olema 0.
