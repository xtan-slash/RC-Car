/*
 * RC Car Controller
 * ESP32 + FlySky CT6B + FS-R6B Receiver (PPM)
 * BTS7960 43A Motor Driver x2
 * 4x Johnson 500 RPM DC Motors (2 per side, parallel)
 *
 * Compatible with ESP32 Arduino Core v3.x (new LEDC API)
 *
 * ══════════════════════════════════════════════════════════════════
 * WIRING:
 *
 *   FS-R6B  PPM pin  → ESP32 GPIO 16
 *   FS-R6B  +        → 5V
 *   FS-R6B  -        → GND
 *
 *   BTS7960 #1 (LEFT side — front-left + rear-left in parallel):
 *     RPWM  → GPIO 25   (forward PWM)
 *     LPWM  → GPIO 26   (reverse PWM)
 *     R_EN  → GPIO 27   (enable, tied with L_EN)
 *     L_EN  → GPIO 27
 *     B+    → Battery positive (7.4V – 11.1V)
 *     B−    → Battery negative
 *     M+/M− → Left motors (front-left & rear-left in parallel)
 *
 *   BTS7960 #2 (RIGHT side — front-right + rear-right in parallel):
 *     RPWM  → GPIO 32   (forward PWM)
 *     LPWM  → GPIO 33   (reverse PWM)
 *     R_EN  → GPIO 14   (enable, tied with L_EN)
 *     L_EN  → GPIO 14
 *     B+    → Battery positive
 *     B−    → Battery negative
 *     M+/M− → Right motors (front-right & rear-right in parallel)
 *
 *   POWER:
 *     Battery B+/B− → BTS7960 power terminals
 *     ESP32 5V      → From BEC/regulator (not directly from LiPo)
 *     Common GND    → All GND rails tied together
 *
 * ══════════════════════════════════════════════════════════════════
 * CT6B CHANNEL MAPPING (PPM channel order):
 *   CH1 → Aileron  (right stick left/right) → STEERING
 *   CH2 → Elevator (right stick up/down)    → THROTTLE
 *   CH5 → Gear switch                       → Speed mode (Normal/Sport)
 *   CH6 → Pitch knob                        → Steering sensitivity trim
 *
 * NO EXTERNAL LIBRARIES NEEDED — pure interrupt-driven PPM parsing.
 * ══════════════════════════════════════════════════════════════════
 */

#include <Arduino.h>

// ─── BTS7960 PINS ─────────────────────────────────────────────────
#define L_RPWM   25
#define L_LPWM   26
#define L_EN     27

#define R_RPWM   32
#define R_LPWM   33
#define R_EN     14

// ─── PPM INPUT ────────────────────────────────────────────────────
#define PPM_PIN          16
#define PPM_CHANNELS     6
#define PPM_SYNC_US      3000
#define PPM_MIN          1000
#define PPM_MAX          2000
#define PPM_MID          1500

// ─── PWM SETTINGS (ESP32 Core v3.x) ──────────────────────────────
#define PWM_FREQ         20000   // 20 kHz — silent for motors
#define PWM_RES          8       // 8-bit: 0-255

// ─── CONTROL TUNING ───────────────────────────────────────────────
#define RC_DEADBAND      40
#define NORMAL_MAX       180
#define SPORT_MAX        255
#define RAMP_STEP        12
#define SIGNAL_TIMEOUT   500     // ms

// ─── PPM STATE (volatile — ISR writes these) ──────────────────────
volatile int     ppmRaw[PPM_CHANNELS];
volatile int     ppmTemp[PPM_CHANNELS];
volatile uint8_t ppmIdx        = 0;
volatile bool    ppmFrameReady = false;
volatile unsigned long lastPulse = 0;

// Safe copy for main loop
int ppmCh[PPM_CHANNELS];

// ─── PPM ISR ──────────────────────────────────────────────────────
void IRAM_ATTR ppmISR() {
  unsigned long now   = micros();
  unsigned long width = now - lastPulse;
  lastPulse = now;

  if (width > PPM_SYNC_US) {
    for (uint8_t i = 0; i < PPM_CHANNELS; i++)
      ppmRaw[i] = ppmTemp[i];
    ppmFrameReady = true;
    ppmIdx = 0;
  } else if (ppmIdx < PPM_CHANNELS) {
    ppmTemp[ppmIdx++] = (int)width;
  }
}

// ─── HELPERS ──────────────────────────────────────────────────────
bool validChannel(int v) {
  return (v >= 800 && v <= 2200);
}

int rcToPercent(int raw) {
  raw = constrain(raw, PPM_MIN, PPM_MAX);
  int offset = raw - PPM_MID;
  if (abs(offset) < RC_DEADBAND) return 0;
  if (offset > 0)
    return map(raw, PPM_MID + RC_DEADBAND, PPM_MAX,  1, 100);
  else
    return map(raw, PPM_MIN, PPM_MID - RC_DEADBAND, -100, -1);
}

// ─── BTS7960 DRIVE ────────────────────────────────────────────────
// ESP32 Core v3.x: ledcWrite(pin, duty) works directly on the pin
void bts7960Drive(int fwdPin, int revPin, int dir, int pwm) {
  pwm = constrain(pwm, 0, 255);
  if (dir > 0) {
    ledcWrite(revPin, 0);
    ledcWrite(fwdPin, pwm);
  } else if (dir < 0) {
    ledcWrite(fwdPin, 0);
    ledcWrite(revPin, pwm);
  } else {
    // Active brake — both HIGH locks motor shaft
    ledcWrite(fwdPin, 255);
    ledcWrite(revPin, 255);
  }
}

void stopAll() {
  ledcWrite(L_RPWM, 0); ledcWrite(L_LPWM, 0);
  ledcWrite(R_RPWM, 0); ledcWrite(R_LPWM, 0);
}

int rampToward(int cur, int tgt) {
  if (cur < tgt) return min(cur + RAMP_STEP, tgt);
  if (cur > tgt) return max(cur - RAMP_STEP, tgt);
  return cur;
}

// ─── MOTOR STATE ──────────────────────────────────────────────────
int  curLeftPwm   = 0, curRightPwm   = 0;
bool lastLeftFwd  = true, lastRightFwd = true;
unsigned long lastValidMs = 0;

// ─── SETUP ────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Serial.println("ESP32 RC Car | FS-R6B PPM | BTS7960 x2 | Core v3.x");

  // Enable pins — held HIGH permanently
  pinMode(L_EN, OUTPUT); digitalWrite(L_EN, HIGH);
  pinMode(R_EN, OUTPUT); digitalWrite(R_EN, HIGH);

  // ESP32 Arduino Core v3.x LEDC API:
  // ledcAttach(pin, frequency, resolution) — no channel numbers needed
  ledcAttach(L_RPWM, PWM_FREQ, PWM_RES);
  ledcAttach(L_LPWM, PWM_FREQ, PWM_RES);
  ledcAttach(R_RPWM, PWM_FREQ, PWM_RES);
  ledcAttach(R_LPWM, PWM_FREQ, PWM_RES);

  stopAll();

  // PPM interrupt
  pinMode(PPM_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(PPM_PIN), ppmISR, RISING);

  Serial.println("Waiting for PPM signal from FS-R6B...");
}

// ─── MAIN LOOP ────────────────────────────────────────────────────
void loop() {
  // Atomic copy of PPM frame
  if (ppmFrameReady) {
    noInterrupts();
    for (int i = 0; i < PPM_CHANNELS; i++) ppmCh[i] = ppmRaw[i];
    ppmFrameReady = false;
    interrupts();
  }

  bool valid = validChannel(ppmCh[0]) && validChannel(ppmCh[1]);

  if (!valid) {
    if (millis() - lastValidMs > SIGNAL_TIMEOUT) {
      stopAll();
      curLeftPwm = curRightPwm = 0;
      Serial.println("[WARN] No PPM signal — motors stopped");
    }
    delay(20);
    return;
  }
  lastValidMs = millis();

  // Parse channels
  int throttlePct = rcToPercent(ppmCh[1]);  // CH2
  int steerPct    = rcToPercent(ppmCh[0]);  // CH1
  int speedMode   = ppmCh[4];               // CH5
  int trimRaw     = ppmCh[5];               // CH6

  int maxPwm = (speedMode >= PPM_MID) ? SPORT_MAX : NORMAL_MAX;

  float sens     = map(constrain(trimRaw, PPM_MIN, PPM_MAX), PPM_MIN, PPM_MAX, 50, 100) / 100.0f;
  int steerMixed = (int)(steerPct * sens);

  // Tank mixing
  int leftPct  = constrain(throttlePct + steerMixed, -100, 100);
  int rightPct = constrain(throttlePct - steerMixed, -100, 100);

  int targetLeft  = map(abs(leftPct),  0, 100, 0, maxPwm);
  int targetRight = map(abs(rightPct), 0, 100, 0, maxPwm);

  int leftDir  = (leftPct  > 0) ? 1 : (leftPct  < 0) ? -1 : 0;
  int rightDir = (rightPct > 0) ? 1 : (rightPct < 0) ? -1 : 0;

  // Reset ramp on direction flip
  if (leftDir  != (lastLeftFwd  ? 1 : -1)) curLeftPwm  = 0;
  if (rightDir != (lastRightFwd ? 1 : -1)) curRightPwm = 0;
  lastLeftFwd  = (leftDir  >= 0);
  lastRightFwd = (rightDir >= 0);

  curLeftPwm  = rampToward(curLeftPwm,  targetLeft);
  curRightPwm = rampToward(curRightPwm, targetRight);

  // Drive BTS7960 boards
  if (leftDir  == 0) bts7960Drive(L_RPWM, L_LPWM, 0, 0);
  else               bts7960Drive(L_RPWM, L_LPWM, leftDir,  curLeftPwm);

  if (rightDir == 0) bts7960Drive(R_RPWM, R_LPWM, 0, 0);
  else               bts7960Drive(R_RPWM, R_LPWM, rightDir, curRightPwm);

  // Debug output (comment out after tuning)
  Serial.printf(
    "CH1:%4d CH2:%4d | Thr:%4d Str:%4d | L:%3d[%s] R:%3d[%s] | %s\n",
    ppmCh[0], ppmCh[1],
    throttlePct, steerPct,
    curLeftPwm,  (leftDir  > 0) ? "FWD" : (leftDir  < 0) ? "REV" : "BRK",
    curRightPwm, (rightDir > 0) ? "FWD" : (rightDir < 0) ? "REV" : "BRK",
    (speedMode >= PPM_MID) ? "SPORT" : "NORMAL"
  );

  delay(20);
}


/* ══════════════════════════════════════════════════════════════════
 * FS-R6B BINDING PROCEDURE
 * ──────────────────────────────────────────────────────────────────
 * 1. Power OFF the transmitter (CT6B).
 * 2. On the FS-R6B, press and hold the BIND button.
 * 3. While holding, apply power to the receiver — LED blinks fast.
 * 4. Turn ON the CT6B transmitter.
 * 5. LED goes solid — binding complete.
 * 6. Power cycle both; solid LED on startup = good.
 *
 * PPM PIN on FS-R6B:
 *   Use the dedicated PPM output (leftmost connector, labelled PPM).
 *   Do NOT use individual CH1-CH6 servo outputs (those are PWM only).
 *
 * TUNING TIPS:
 *   Creeping at center stick  → increase RC_DEADBAND (try 60)
 *   Sluggish response         → increase RAMP_STEP (try 20)
 *   Wrong spin direction      → swap M+ and M- on that BTS7960
 *   Best speed                → 3S LiPo (11.1V)
 *   BTS7960 getting hot       → add heatsinks for sustained runs
 *
 * ESP32 CORE VERSION NOTE:
 *   This code uses the v3.x LEDC API:
 *     ledcAttach(pin, freq, resolution)   <-- replaces ledcSetup + ledcAttachPin
 *     ledcWrite(pin, duty)                <-- pin-based, no channel number needed
 *   If you downgrade to Core v2.x, replace with:
 *     ledcSetup(channel, freq, resolution)
 *     ledcAttachPin(pin, channel)
 *     ledcWrite(channel, duty)
 * ══════════════════════════════════════════════════════════════════
 */
