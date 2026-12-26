/*
 * drum_trigger.ino -- piezo drum trigger to MIDI, for Arduino Mega2560.
 *
 * One piezo per pad, plus a rim SWITCH on the dual-zone pads, plus an
 * optical hi-hat pedal. Sends MIDI on channel 10 (GM percussion).
 *
 * PAD SENSING
 *
 * The dual-zone pads do NOT have two piezos. Each has one piezo for the
 * whole pad and a membrane switch under the rim. The switch generates
 * nothing by itself -- it says WHERE the pad was struck, while the piezo
 * says HOW HARD:
 *
 *     velocity   <- the piezo peak
 *     which note <- the rim switch state at the time of the hit
 *
 * An earlier version treated the rim as a second piezo and compared the
 * two. That could never work. With a 1M to ground on the input, an open
 * switch reads 0 V and a closed switch shorts to ground and also reads
 * 0 V. Measured, the "rim" input only ever saw 4-13% of the head, even
 * when the rim was struck -- that was crosstalk through the shell, not a
 * sensor.
 *
 * Wiring, per piezo (see schematic.md and pinout.md):
 *
 *   piezo + --+--[2k2]---------------- An
 *             +--[ 1M ]--+
 *             +---|<|----+             4V7 or 5V1 zener, band toward piezo
 *   piezo - --+----------+------------ GND
 *
 * Rim switches need no front end at all -- no 1M, no zener, no series
 * resistor. They sit on digital pins using the AVR's internal pull-up:
 * open reads HIGH, closed shorts to ground and reads LOW.
 *
 * HOW A HIT IS PROCESSED
 *
 * A piezo hit is a decaying oscillation, so the first sample over threshold
 * is not the loudest. When any pad crosses THRESHOLD we scan every pad for
 * SCAN_MS in one shared window tracking peaks, then resolve all pads
 * together. Rim switches are sampled at both ends of that window: a switch
 * closed by a stick stays closed for milliseconds, so two samples catch it
 * whether it closes slightly before or after the piezo peaks.
 *
 * TUNING
 *
 *   THRESHOLD   raise if pads self-trigger, lower if soft hits are missed.
 *               Boot prints every pad's noise floor and rim switch state.
 *   PEAK_MAX    the reading a hard hit actually produces -> velocity 127.
 *   GAMMA       <1 lifts soft and medium hits; 1.0 is linear.
 *   SCAN_MS     diagnostics warn when a peak lands at the window edge,
 *               meaning velocity is understated. Foam under the piezo pulls
 *               peaks earlier and lets this come down.
 *   MASK_MS     raise if one hit makes two notes; too high swallows rolls.
 *   XTALK_RATIO cross-pad rejection, off by default.
 */

/*
 * TRANSPORT -- where the MIDI goes.
 *
 *   0  Serial1, pin 18 (TX1), 31250 baud, into a DIN socket and a USB-MIDI
 *      cable. Diagnostics on USB serial at 115200, readable with
 *      zone_monitor.ps1.
 *
 *   1  USB serial at 115200, straight to midi_play.ps1 -Serial or the Pi
 *      bridge in pi/serial_midi_bridge.py. Diagnostics move to Serial2
 *      (pin 16) because raw MIDI bytes and text cannot share one port.
 */
#define MIDI_OVER_USB 0

#if MIDI_OVER_USB
  #define MIDI_PORT  Serial
  #define MIDI_BAUD  115200
  #define DBG        Serial2
#else
  #define MIDI_PORT  Serial1
  #define MIDI_BAUD  31250
  #define DBG        Serial
#endif
#define DBG_BAUD 115200

// ---------------------------------------------------------------- tuning ---
const int      THRESHOLD   = 50;     // ADC counts, 0-1023
const int      PEAK_MAX    = 850;    // hard hit reading -> velocity 127
const float    GAMMA       = 0.6f;   // <1 lifts soft hits, 1.0 = linear
const uint8_t  SCAN_MS     = 7;      // shared peak-search window
const uint16_t MASK_MS     = 50;     // retrigger lockout, per pad
const uint8_t  MIDI_CH     = 9;      // 9 = MIDI channel 10, GM percussion
const uint8_t  VEL_MIN     = 1;
const uint8_t  VEL_MAX     = 127;

/*
 * Cross-pad crosstalk rejection. Any pad peaking below XTALK_RATIO of the
 * loudest in the same window is treated as shell vibration and suppressed.
 * Off by default: it cannot tell crosstalk from a genuinely quiet
 * simultaneous hit -- a soft kick under a hard snare looks identical.
 * Try 0.3 if ghost notes actually bother you.
 */
const float    XTALK_RATIO = 0.25f;

/*
 * Retrigger suppression. A fixed threshold cannot tell a soft hit from the
 * ringing tail of a loud one -- measured, a snare hit peaking at 749 was
 * followed by phantom hits of 55, 58 and 74 once the mask expired.
 *
 * So after a hit the pad's threshold starts at a fraction of that hit's
 * peak and decays back to THRESHOLD. A tail at 10% of the strike is
 * rejected; a genuine hard hit straight afterwards still gets through, and
 * once the decay has run its course soft hits are heard normally. This is
 * what lets MASK_MS stay short enough for fast rolls.
 */
const float    RETRIG_RATIO    = 0.45f;   // of the previous peak
const uint16_t RETRIG_DECAY_MS = 150;     // time to fall back to THRESHOLD

/*
 * Crosstalk rejection needs to outlive a single scan window. Shell
 * vibration from a hard hit keeps tripping neighbouring pads for tens of
 * milliseconds afterwards, in their own later windows, where the in-window
 * comparison cannot see it. So the loudest recent hit stays the reference
 * for this long.
 */
const uint16_t XTALK_WINDOW_MS = 60;

// ------------------------------------------------------- hi-hat pedal ------
/*
 * Optical pedal: IR emitter and detector, so it needs power and returns a
 * continuous position.
 *
 *   tip    DB25 pin 3   -> A6     signal
 *   ring   DB25 pin 16  -> D22    +5V
 *   sleeve DB25 pin 4   -> GND
 *
 * The supply comes from a digital pin rather than the 5V rail. TRS jacks
 * short while being inserted -- the tip contact sweeps across the ring and
 * sleeve before seating -- so a supply on the ring is briefly grounded on
 * every plug-in. From the rail that browns out the board; from a pin it
 * cannot, because the pin current-limits. Valid only while the sensor
 * stays within the pin's 20 mA rating.
 *
 * Expect slightly under 5 V at the sensor, since a pin sags under load.
 * That shifts the readings, which calibration absorbs -- but it means
 * recalibrating if the supply ever moves back to the rail.
 *
 * Calibrated here: up ~527, down ~141. The sensor reads LOWER as the pedal
 * goes down, so MIN is numerically larger than MAX. That is correct, not a
 * typo; map() handles a descending range, and this way 0 still means open
 * and 127 still means closed.
 */
const uint8_t  HAT_POWER_PIN   = 22;
const uint8_t  HAT_PIN         = A6;
const bool     HAT_INVERT      = false;
const int      HAT_RAW_MIN     = 527;    // pedal fully UP
const int      HAT_RAW_MAX     = 141;    // pedal fully DOWN
const uint8_t  HAT_CLOSE_AT    = 80;     // CC value at or above = closed
const uint8_t  HAT_OPEN_AT     = 60;     // CC value at or below = open
const uint8_t  HAT_PEDAL_NOTE  = 44;     // GM "Pedal Hi-Hat", the chick
const uint8_t  HAT_CC          = 4;      // GM Foot Controller
const uint16_t HAT_CC_INTERVAL = 20;
const uint8_t  HAT_POLL_MS     = 5;
const uint8_t  HAT_OVERSAMPLE  = 4;
const uint8_t  HAT_CC_DEADBAND = 2;

bool          hatClosed    = false;
uint8_t       hatValue     = 0;
int           hatLastCC    = -1;
unsigned long hatLastCCAt  = 0;
unsigned long hatLastPoll  = 0;

// -------------------------------------------------------------- status ----
/*
 * Panel LEDs, driven by which pad you hit. They latch: a pad lights its LED
 * and it stays lit until the snare clears all three. Edit ledForPad[].
 */
const uint8_t  LED_GREEN       = 10;
const uint8_t  LED_YELLOW      = 11;
const uint8_t  LED_RED         = 12;
const bool     LED_ACTIVE_HIGH = true;

enum LedAction : uint8_t { LED_KEEP, LED_CLEAR, LED_GREEN_ON, LED_RED_ON, LED_YELLOW_ON };

bool bootFault = false;

void ledWrite(uint8_t pin, bool on) {
  digitalWrite(pin, (on == LED_ACTIVE_HIGH) ? HIGH : LOW);
}

void ledsAllOff() {
  ledWrite(LED_GREEN,  false);
  ledWrite(LED_YELLOW, false);
  ledWrite(LED_RED,    false);
}

// ------------------------------------------------------------------ pads ---
const uint8_t NO_RIM = 0xFF;

struct Pad {
  uint8_t     pin;        // piezo, analog input
  uint8_t     note;       // note for a head hit
  uint8_t     altNote;    // hi-hat only: note when the pedal is UP. 0 = none
  uint8_t     rimPin;     // rim switch, digital input, or NO_RIM
  uint8_t     rimNote;    // note when the rim switch is closed
  const char *name;
};

/*
 * Rim switch pins carry the pad's loom colour: D23 blue, D24 green,
 * D25 grey, D26 white. A5/A9/A11/A13 are free again now that the rims are
 * switches rather than piezos.
 */
Pad pads[] = {
  //  piezo note alt  rimSw   rimNote name
  { A0,  36,  0,  NO_RIM, 0,  "Kick"  },   // DB25 2     brown
  { A1,  42, 46,  NO_RIM, 0,  "Hat"   },   // DB25 1     red   42 closed/46 open
  { A2,  49,  0,  NO_RIM, 0,  "Crash" },   // DB25 6     yellow
  { A3,  51,  0,  NO_RIM, 0,  "Ride"  },   // DB25 17    violet
  { A4,  43,  0,  24,    41,  "Tom3"  },   // DB25 9/22  green
  { A8,  48,  0,  23,    50,  "Tom1"  },   // DB25 12/25 blue
  { A10, 47,  0,  26,    45,  "Tom2"  },   // DB25 23/11 white
  { A12, 38,  0,  25,    37,  "Snare" },   // DB25 20/8  grey  37 = side stick
};

const uint8_t PAD_COUNT = sizeof(pads) / sizeof(pads[0]);

// One entry per pad, same order as pads[].
const uint8_t ledForPad[] = {
  LED_KEEP,        // Kick
  LED_GREEN_ON,    // Hat
  LED_RED_ON,      // Crash
  LED_YELLOW_ON,   // Ride
  LED_KEEP,        // Tom3
  LED_KEEP,        // Tom1
  LED_KEEP,        // Tom2
  LED_CLEAR,       // Snare
};

int           padPeak[PAD_COUNT];
unsigned long padPeakAt[PAD_COUNT];
bool          padRimHit[PAD_COUNT];
unsigned long padMaskedUntil[PAD_COUNT];
int           padLastPeak[PAD_COUNT];
unsigned long padLastHitAt[PAD_COUNT];

int           recentLoudPeak = 0;
unsigned long recentLoudAt   = 0;

void applyLedAction(uint8_t pad) {
  if (pad >= sizeof(ledForPad)) return;
  switch (ledForPad[pad]) {
    case LED_CLEAR:      ledsAllOff();                break;
    case LED_GREEN_ON:   ledWrite(LED_GREEN,  true);  break;
    case LED_RED_ON:     ledWrite(LED_RED,    true);  break;
    case LED_YELLOW_ON:  ledWrite(LED_YELLOW, true);  break;
    default:                                          break;
  }
}

// ------------------------------------------------------------------ midi ---
void sendMidi(uint8_t status, uint8_t d1, uint8_t d2) {
  MIDI_PORT.write(status);
  MIDI_PORT.write(d1);
  MIDI_PORT.write(d2);
  MIDI_PORT.flush();
}

void fireNote(uint8_t note, uint8_t vel) {
  sendMidi(0x90 | MIDI_CH, note, vel);
  sendMidi(0x80 | MIDI_CH, note, 0);     // percussion is one-shot
}

uint8_t peakToVelocity(int peak) {
  float norm = (float)(peak - THRESHOLD) / (float)(PEAK_MAX - THRESHOLD);
  if (norm < 0.0f) norm = 0.0f;
  if (norm > 1.0f) norm = 1.0f;
  int vel = VEL_MIN + (int)(pow(norm, GAMMA) * (VEL_MAX - VEL_MIN) + 0.5f);
  if (vel < VEL_MIN) vel = VEL_MIN;
  if (vel > VEL_MAX) vel = VEL_MAX;
  return (uint8_t)vel;
}

// Pulled up internally, so a closed switch reads LOW.
bool rimClosed(uint8_t rimPin) {
  return digitalRead(rimPin) == LOW;
}

/*
 * Speed up the ADC. The default prescaler gives ~112 us per analogRead,
 * only a few samples per pad inside the scan window. Prescaler 16 gives
 * ~16 us. Above 200 kHz the datasheet stops guaranteeing all ten bits,
 * which does not matter here -- PEAK_MAX is calibrated against whatever
 * the ADC actually reports.
 */
void fastADC() {
  ADCSRA = (ADCSRA & ~0x07) | 0x04;
}

/*
 * The level this pad must beat right now: THRESHOLD normally, raised just
 * after a hit and decaying linearly back down over RETRIG_DECAY_MS.
 */
int dynamicThreshold(uint8_t i, unsigned long now) {
  unsigned long dt = now - padLastHitAt[i];
  if (dt >= RETRIG_DECAY_MS) return THRESHOLD;
  float k = 1.0f - (float)dt / (float)RETRIG_DECAY_MS;
  return THRESHOLD + (int)(padLastPeak[i] * RETRIG_RATIO * k);
}

void serviceHatPedal(unsigned long now);
void ledService(unsigned long now);

// ----------------------------------------------------------------- setup ---
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(LED_GREEN,  OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED,    OUTPUT);

  pinMode(HAT_POWER_PIN, OUTPUT);
  digitalWrite(HAT_POWER_PIN, HIGH);        // power the pedal's IR emitter

  for (uint8_t i = 0; i < PAD_COUNT; i++) {
    if (pads[i].rimPin != NO_RIM) pinMode(pads[i].rimPin, INPUT_PULLUP);
    padMaskedUntil[i] = 0;
    padLastPeak[i]    = 0;
    padLastHitAt[i]   = 0;
  }

  // Brief lamp test, so a dead LED is obvious rather than ambiguous.
  ledWrite(LED_GREEN, true); ledWrite(LED_YELLOW, true); ledWrite(LED_RED, true);
  delay(250);
  ledsAllOff();

  MIDI_PORT.begin(MIDI_BAUD);
  DBG.begin(DBG_BAUD);
  fastADC();
  delay(300);

  // Seed the pedal state from where it actually is, so the first reading
  // does not fire a spurious chick.
  {
    int raw = analogRead(HAT_PIN);
    if (HAT_INVERT) raw = 1023 - raw;
    int v = map(raw, HAT_RAW_MIN, HAT_RAW_MAX, 0, 127);
    if (v < 0) v = 0;
    if (v > 127) v = 127;
    hatValue  = (uint8_t)v;
    hatClosed = (v >= HAT_CLOSE_AT);
  }

#if MIDI_OVER_USB
  DBG.println(F("drum_trigger -- MIDI on USB serial, 115200, ch 10"));
#else
  DBG.println(F("drum_trigger -- MIDI on pin 18 (TX1), 31250, ch 10"));
#endif
  DBG.print(F("pads ")); DBG.print(PAD_COUNT);
  DBG.print(F("  threshold ")); DBG.print(THRESHOLD);
  DBG.print(F("  peakmax ")); DBG.print(PEAK_MAX);
  DBG.print(F("  gamma ")); DBG.print(GAMMA);
  DBG.print(F("  scan ")); DBG.print(SCAN_MS);
  DBG.print(F("ms  mask ")); DBG.print(MASK_MS); DBG.println(F("ms"));
  DBG.print(F("hat pedal A6 raw ")); DBG.print(analogRead(HAT_PIN));
  DBG.print(F(" -> ")); DBG.print(hatValue);
  DBG.print(F(", ")); DBG.println(hatClosed ? F("closed") : F("open"));

  DBG.println(F("measuring noise floor, keep still..."));
  uint8_t flagged = 0;
  for (uint8_t i = 0; i < PAD_COUNT; i++) {
    int peak = 0;
    unsigned long until = millis() + 200;
    while (millis() < until) {
      int v = analogRead(pads[i].pin);
      if (v > peak) peak = v;
    }
    DBG.print(F("  ")); DBG.print(pads[i].name);
    DBG.print(F("  idle ")); DBG.print(peak);
    if (pads[i].rimPin != NO_RIM) {
      DBG.print(F("   rim D")); DBG.print(pads[i].rimPin);
      DBG.print(rimClosed(pads[i].rimPin) ? F(" CLOSED") : F(" open"));
    }
    if (peak >= THRESHOLD) { DBG.print(F("   <-- NOISY")); flagged++; }
    DBG.println();
  }
  if (flagged) {
    bootFault = true;
    DBG.print(F("WARNING: ")); DBG.print(flagged);
    DBG.println(F(" pad(s) above threshold at rest."));
  }

  // The LEDs belong to the pads from here on, so a fault cannot sit on one.
  // Flash all three instead -- distinct from anything playing produces.
  if (bootFault) {
    for (uint8_t i = 0; i < 3; i++) {
      ledWrite(LED_GREEN, true); ledWrite(LED_YELLOW, true); ledWrite(LED_RED, true);
      delay(150);
      ledsAllOff();
      delay(150);
    }
  }

  DBG.println(F("ready -- hit a pad"));
}

// ------------------------------------------------------------------ loop ---
void loop() {
  unsigned long now = millis();

  serviceHatPedal(now);

  bool triggered = false;
  for (uint8_t i = 0; i < PAD_COUNT; i++) {
    if (now < padMaskedUntil[i]) continue;
    if (analogRead(pads[i].pin) >= dynamicThreshold(i, now)) { triggered = true; break; }
  }
  if (!triggered) {
    ledService(now);
    return;
  }

  for (uint8_t i = 0; i < PAD_COUNT; i++) {
    padPeak[i]   = 0;
    padPeakAt[i] = 0;
    // Sample each rim switch at the start of the window. A switch closed by
    // a stick stays closed for milliseconds, so sampling at both ends is
    // plenty and costs far less than polling it on every pass.
    padRimHit[i] = (pads[i].rimPin != NO_RIM) && rimClosed(pads[i].rimPin);
  }

  unsigned long t0 = micros();
  unsigned long window = (unsigned long)SCAN_MS * 1000UL;
  while (micros() - t0 < window) {
    for (uint8_t i = 0; i < PAD_COUNT; i++) {
      int v = analogRead(pads[i].pin);
      if (v > padPeak[i]) { padPeak[i] = v; padPeakAt[i] = micros() - t0; }
    }
  }

  for (uint8_t i = 0; i < PAD_COUNT; i++) {
    if (pads[i].rimPin != NO_RIM && !padRimHit[i]) {
      padRimHit[i] = rimClosed(pads[i].rimPin);      // and again at the end
    }
  }

  int globalMax = 0;
  for (uint8_t i = 0; i < PAD_COUNT; i++) {
    if (padPeak[i] > globalMax) globalMax = padPeak[i];
  }

  for (uint8_t i = 0; i < PAD_COUNT; i++) {
    if (now < padMaskedUntil[i]) continue;
    int needed = dynamicThreshold(i, now);
    if (padPeak[i] < needed) continue;

    // Crosstalk reference: the loudest pad in this window, or the loudest
    // recent hit if that was louder and is still within the window.
    int reference = globalMax;
    if ((now - recentLoudAt) < XTALK_WINDOW_MS && recentLoudPeak > reference) {
      reference = recentLoudPeak;
    }
    bool suppressed = (XTALK_RATIO > 0.0f) &&
                      ((float)padPeak[i] < reference * XTALK_RATIO);

    if (!suppressed) {
      uint8_t note = pads[i].note;
      if (pads[i].rimPin != NO_RIM && padRimHit[i]) note = pads[i].rimNote;
      else if (pads[i].altNote && !hatClosed)       note = pads[i].altNote;

      uint8_t vel = peakToVelocity(padPeak[i]);
      fireNote(note, vel);

      DBG.print(pads[i].name);
      DBG.print(F("  peak ")); DBG.print(padPeak[i]);
      if (pads[i].rimPin != NO_RIM) DBG.print(padRimHit[i] ? F("  RIM") : F("  head"));
      if (pads[i].altNote)          DBG.print(hatClosed ? F("  closed") : F("  open"));
      DBG.print(F("  note ")); DBG.print(note);
      DBG.print(F("  vel ")); DBG.print(vel);
      DBG.print(F("  peak@ ")); DBG.print(padPeakAt[i]); DBG.print(F("us"));
      if (padPeakAt[i] > window - 600UL) DBG.print(F("  <-- raise SCAN_MS"));
      if (padPeak[i] >= PEAK_MAX)        DBG.print(F("  <-- raise PEAK_MAX"));
      DBG.println();

      digitalWrite(LED_BUILTIN, HIGH);
      applyLedAction(i);

      padLastPeak[i]  = padPeak[i];
      padLastHitAt[i] = millis();
      if (padPeak[i] > recentLoudPeak ||
          (millis() - recentLoudAt) > XTALK_WINDOW_MS) {
        recentLoudPeak = padPeak[i];
        recentLoudAt   = millis();
      }
    } else {
      DBG.print(pads[i].name);
      DBG.print(F(": suppressed as crosstalk, peak "));
      DBG.print(padPeak[i]);
      DBG.print(F(" vs loudest ")); DBG.println(reference);
    }

    padMaskedUntil[i] = millis() + MASK_MS;
  }

  ledService(millis());
}

/*
 * Read the pedal position, publish it as CC#4, and derive open/closed.
 * Crossing into closed also fires the pedal-hat note -- the chick you get
 * from shutting the hats without striking them.
 *
 * The two switch points are deliberately apart: with a single threshold the
 * hats would chatter at the boundary. The CC deadband is the same idea
 * applied to traffic -- a held pedal still dithers by a count or two, and
 * without it the firmware would report an unchanging position every 20 ms
 * forever.
 */
void serviceHatPedal(unsigned long now) {
  if (now - hatLastPoll < HAT_POLL_MS) return;
  hatLastPoll = now;

  long sum = 0;
  for (uint8_t i = 0; i < HAT_OVERSAMPLE; i++) sum += analogRead(HAT_PIN);
  int raw = (int)(sum / HAT_OVERSAMPLE);
  if (HAT_INVERT) raw = 1023 - raw;

  int v = map(raw, HAT_RAW_MIN, HAT_RAW_MAX, 0, 127);
  if (v < 0)   v = 0;
  if (v > 127) v = 127;
  hatValue = (uint8_t)v;

  bool atEnd = (v == 0 || v == 127) && (v != hatLastCC);
  bool moved = (hatLastCC < 0) || (abs(v - hatLastCC) >= HAT_CC_DEADBAND);
  if ((moved || atEnd) && (now - hatLastCCAt) >= HAT_CC_INTERVAL) {
    sendMidi(0xB0 | MIDI_CH, HAT_CC, (uint8_t)v);
    hatLastCC   = v;
    hatLastCCAt = now;
  }

  if (!hatClosed && v >= HAT_CLOSE_AT) {
    hatClosed = true;
    fireNote(HAT_PEDAL_NOTE, 100);
    DBG.print(F("Hat: closed at ")); DBG.println(v);
  } else if (hatClosed && v <= HAT_OPEN_AT) {
    hatClosed = false;
    DBG.print(F("Hat: open at ")); DBG.println(v);
  }
}

// Non-blocking flash of the on-board LED. The panel LEDs latch and are not
// timed, so nothing here touches them.
void ledService(unsigned long now) {
  static unsigned long builtinOff = 0;
  if (digitalRead(LED_BUILTIN) == HIGH && builtinOff == 0) builtinOff = now + 20;
  if (builtinOff && now > builtinOff) { digitalWrite(LED_BUILTIN, LOW); builtinOff = 0; }
}
