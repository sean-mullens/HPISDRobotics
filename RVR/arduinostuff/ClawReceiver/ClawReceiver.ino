#include <Arduino.h>
#if defined(ARDUINO_ARCH_ESP32)
#include "LoRaTransport.h"
#include <Bluepad32.h>   // PS5 controller (needs the "ESP32 + Bluepad32" board)

// LEDC PWM, works on ESP32 core 2.x and 3.x; no Servo library required.
// External supply powers the servo motor; GPIO4 supplies its signal only.
static bool configured = false;
static bool servoAttached = false;
static int lastAngle = -1;

// ===================== PS5 + RVR settings =====================
const bool DRIVE_ENABLED   = true;  // false = PS5 moves the claw only
const int  CLAW_REST_DEG   = 0;     // claw open
const int  CLAW_FULL_DEG   = 135;   // claw closed (try 180 later)
const int  CLAW_MAX_STEP   = 4;     // max degrees per update (smooth)
const int  MAX_DRIVE_SPEED = 180;   // 0-255
const int  STICK_DEADZONE  = 40;    // stick range is -512..512
const int  RVR_TX_PIN      = 13;    // -> RVR "RX"
const int  RVR_RX_PIN      = 14;    // -> RVR "TX"

ControllerPtr pad = nullptr;
float clawAngle = CLAW_REST_DEG;
bool clawClosed = false;   // X toggles this
bool lastX = false;        // X state last update, for press detection
unsigned long lastPadMs = 0;
unsigned long lastDebugMs = 0;
unsigned long lastWakeMs = 0;
uint8_t rvrSeq = 0;
// ===============================================================

// ===================== Winch (LoRa to LilyGO B) =====================
// Same sketch on both boards. 0 = LilyGO A (PS5 + RVR + claw), 1 = LilyGO B (winch).
#ifndef WINCH_BOARD
#define WINCH_BOARD 0
#endif
const int TRIGGER_DEADZONE = 40;              // L2/R2 range is 0..1023
const unsigned long WINCH_MIN_GAP_MS = 100;   // A: fastest resend (each send blocks ~40 ms)
const unsigned long WINCH_RESEND_MS  = 250;   // A: resend even if nothing changed
const unsigned long WINCH_TIMEOUT_MS = 800;   // B: stop if nothing heard this long
const uint16_t WINCH_STOP_US = 1500;          // B: trim this if it creeps when stopped
const uint16_t WINCH_SPAN_US = 1000;          // B: 1500 +/- this at full trigger (500 if it glitches at full)
const bool     WINCH_REVERSE = false;         // B: true if R2 lets it down
const int      WINCH_UP_PERCENT = 55;         // B: up speed as % of down speed (100 = same). 55 + buck at 8.1 V = up +20%, down +10% vs 50 @ 7.4 V
const uint8_t  KEY_WINCH_SPEED = 90;          // A: keyboard speed, 1..90 (90 = full)
const unsigned long KEY_HOLD_MS = 400;        // A: keyboard winch stops if main.py goes quiet

uint8_t winchTarget = ServoLink::WINCH_STOP;  // A: what goes on the air
uint8_t padWinch = ServoLink::WINCH_STOP;     // A: from L2/R2
uint8_t keyWinch = ServoLink::WINCH_STOP;     // A: from the keyboard via main.py
unsigned long keyWinchMs = 0;
uint8_t winchSent = 255;                      // A: last value on the air
uint8_t winchNow = 255;                       // B: what the servo is doing
uint32_t winchSession = 0, winchSeq = 0;
unsigned long lastWinchSendMs = 0, lastHeardMs = 0;
// ===============================================================

const int SERVO_CH = 4;   // PWM channel for the servo (older ESP32 core API)

// core 3.x (Bluepad32 board 4.x) dropped ledcSetup/ledcAttachPin and writes by pin
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define SERVO_OUT SERVO_PIN
#else
  #define SERVO_OUT SERVO_CH
#endif

void servoWriteDuty(uint32_t duty) {
  if (!servoAttached) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttachChannel(SERVO_PIN, 50, 16, SERVO_CH);   // 50 Hz, 16-bit
#else
    ledcSetup(SERVO_CH, 50, 16);        // 50 Hz, 16-bit
    ledcAttachPin(SERVO_PIN, SERVO_CH);
#endif
    servoAttached = true;
  }
  ledcWrite(SERVO_OUT, duty);
}

bool commandServo(uint8_t angle) {
  servoWriteDuty(ServoLink::servoDuty(angle, SERVO_MIN_US, SERVO_MAX_US));
  lastAngle = angle;
  return true;
}

// ===================== Sphero RVR serial =====================
void rvrByte(uint8_t b) {
  if (b == 0x8D || b == 0xD8 || b == 0xAB) { Serial2.write(0xAB); Serial2.write(b & ~0x88); }
  else Serial2.write(b);
}

void rvrSend(uint8_t target, uint8_t did, uint8_t cid, const uint8_t *data, uint8_t len) {
  uint8_t hdr[6] = {0x3A, target, 0x01, did, cid, rvrSeq++};
  uint8_t sum = 0;
  Serial2.write(0x8D);
  for (uint8_t b : hdr) { sum += b; rvrByte(b); }
  for (uint8_t i = 0; i < len; i++) { sum += data[i]; rvrByte(data[i]); }
  rvrByte((uint8_t)~sum);
  Serial2.write(0xD8);
}

void rvrWake() { rvrSend(0x11, 0x13, 0x0D, nullptr, 0); }

void rvrRawMotors(int left, int right) {   // -255..255 each
  uint8_t d[4] = {
    (uint8_t)(left  > 0 ? 1 : left  < 0 ? 2 : 0), (uint8_t)abs(left),
    (uint8_t)(right > 0 ? 1 : right < 0 ? 2 : 0), (uint8_t)abs(right)
  };
  rvrSend(0x12, 0x16, 0x01, d, 4);
}

int deadzone(int v) { return abs(v) < STICK_DEADZONE ? 0 : v; }

void onPadConnected(ControllerPtr ctl) {
  if (pad == nullptr) { pad = ctl; Serial.println("PS5 controller connected"); rvrWake(); }
}

void onPadDisconnected(ControllerPtr ctl) {
  if (pad == ctl) { pad = nullptr; Serial.println("PS5 DISCONNECTED - motors + winch stopped"); rvrRawMotors(0, 0); padWinch = ServoLink::WINCH_STOP; }
}

void handlePad() {
  BP32.update();
  if (!pad || !pad->isConnected()) return;
  if (millis() - lastPadMs < 20) return;     // 50 updates per second
  lastPadMs = millis();

  // Keep the RVR awake (it falls asleep if it gets no wake for a while)
  if (millis() - lastWakeMs > 3000) { lastWakeMs = millis(); rvrWake(); }

  // X (Cross) toggles the claw: press once to close, again to open.
  // Bluepad32 uses Xbox names, so PS Cross = a().
  bool xBtn = pad->a();
  if (xBtn && !lastX) clawClosed = !clawClosed;
  lastX = xBtn;

  // R2 reels the winch up, L2 lets it down. Bluepad32: throttle() = R2, brake() = L2.
  padWinch = ServoLink::winchAngle(pad->throttle(), pad->brake(), TRIGGER_DEADZONE);

  int left = 0, right = 0;
  if (DRIVE_ENABLED) {
    int y = -deadzone(pad->axisY());
    int x =  deadzone(pad->axisX());
    left  = constrain(map(y + x, -512, 512, -MAX_DRIVE_SPEED, MAX_DRIVE_SPEED), -MAX_DRIVE_SPEED, MAX_DRIVE_SPEED);
    right = constrain(map(y - x, -512, 512, -MAX_DRIVE_SPEED, MAX_DRIVE_SPEED), -MAX_DRIVE_SPEED, MAX_DRIVE_SPEED);
    rvrRawMotors(left, right);
  }

  if (millis() - lastDebugMs > 300) {
    lastDebugMs = millis();
    Serial.printf("X:%d %s  LX:%4d  LY:%4d  | claw:%3d deg  | motors L:%4d R:%4d  | winch:%3d\n",
                  lastX, clawClosed ? "CLOSED" : "OPEN  ", pad->axisX(), pad->axisY(),
                  lastAngle, left, right, winchTarget);
  }
}
// Steps the claw toward open/closed. Runs whether X came from the PS5 or from
// main.py over USB. Only writes while moving.
unsigned long lastClawMs = 0;
void updateClaw() {
  if (millis() - lastClawMs < 20) return;
  lastClawMs = millis();
  float target = clawClosed ? CLAW_FULL_DEG : CLAW_REST_DEG;
  float diff = constrain(target - clawAngle, -CLAW_MAX_STEP, CLAW_MAX_STEP);
  if (diff == 0) return;
  clawAngle += diff;
  commandServo((uint8_t)clawAngle);
}

// A: radio the winch speed to LilyGO B. Sends on change (at most every 100 ms)
// plus a heartbeat, so B can tell the link is alive and stop when it isn't.
void sendWinch() {
  // keyboard wins while its keys keep arriving, otherwise the triggers
  const bool keyHeld = keyWinchMs && millis() - keyWinchMs < KEY_HOLD_MS;
  winchTarget = keyHeld ? keyWinch : padWinch;
  if (!radioReady) return;
  const unsigned long since = millis() - lastWinchSendMs;
  if (since < WINCH_MIN_GAP_MS) return;
  if (winchTarget == winchSent && since < WINCH_RESEND_MS) return;
  const ServoLink::Packet p = {ServoLink::COMMAND, winchTarget, winchSession, winchSeq++};
  lastWinchSendMs = millis();
  if (!sendPacket(p)) { Serial.println("Winch send failed; radio will reinit."); return; }
  if (winchTarget != winchSent) Serial.printf("winch sent %3d (%s)\n", winchTarget,
      winchTarget > ServoLink::WINCH_STOP ? "up" : winchTarget < ServoLink::WINCH_STOP ? "down" : "stop");
  winchSent = winchTarget;
}

// B: drive the 360 winch servo. 90 = stop.
void setWinch(uint8_t angle) {
  winchNow = angle;
  if (angle > ServoLink::WINCH_STOP)   // going up: slow it down
    angle = ServoLink::WINCH_STOP + (angle - ServoLink::WINCH_STOP) * WINCH_UP_PERCENT / 100;
  servoWriteDuty(ServoLink::usDuty(
      ServoLink::winchPulseUs(angle, WINCH_STOP_US, WINCH_SPAN_US, WINCH_REVERSE)));
}

void winchLoop() {
  maintainRadio();
  ServoLink::Packet p;
  if (radioReady && receivePacket(p) && p.type == ServoLink::COMMAND) {
    lastHeardMs = millis();
    if (p.angle != winchNow) {
      setWinch(p.angle);
      Serial.printf("winch %3d  (%s)\n", p.angle,
                    p.angle > ServoLink::WINCH_STOP ? "up" : p.angle < ServoLink::WINCH_STOP ? "down" : "stop");
    }
  }
  if (winchNow != ServoLink::WINCH_STOP && millis() - lastHeardMs > WINCH_TIMEOUT_MS) {
    setWinch(ServoLink::WINCH_STOP);
    Serial.println("LINK LOST - winch stopped");
  }
  delay(1);
}

// USB serial from main.py / Serial Monitor: x = toggle claw, p = radio status,
// u / d = winch up / down (resend to keep it going), s = winch stop
void handleSerial() {
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == 'x' || c == 'X') {
      clawClosed = !clawClosed;
      Serial.printf("USB X: claw %s\n", clawClosed ? "CLOSED" : "OPEN");
    } else if (c == 'u' || c == 'd') {
      keyWinch = c == 'u' ? ServoLink::WINCH_STOP + KEY_WINCH_SPEED : ServoLink::WINCH_STOP - KEY_WINCH_SPEED;
      keyWinchMs = millis();
    } else if (c == 's') {
      keyWinch = ServoLink::WINCH_STOP;
      keyWinchMs = 0;
    } else if (c == 'p' || c == 'P') {
      printRadioStatus();
      Serial.printf("Last servo target: %d\n", lastAngle);
    }
  }
}
// ===============================================================

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(250);
  Serial.println(WINCH_BOARD ? "\n=== LILYGO B: WINCH ===" : "\n=== LILYGO A: PS5 + RVR + CLAW ===");
  configured = hardwareConfigured();
  if (!configured) return;
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW); // no pulses until first valid command
  pinMode(RADIO_CS, OUTPUT);
  Serial.println(beginRadio() ? "Radio ready!" : "Radio unavailable; will retry.");
  printRadioStatus();

  if (WINCH_BOARD) {
    setWinch(ServoLink::WINCH_STOP);   // hold still until LilyGO A talks
    Serial.println("WINCH BOARD: R2 up / L2 down on the PS5 (via LilyGO A).");
    return;
  }
  winchSession = esp_random();

  Serial2.begin(115200, SERIAL_8N1, RVR_RX_PIN, RVR_TX_PIN);
  BP32.setup(&onPadConnected, &onPadDisconnected);
  Serial.println("PS5: hold PS + Create to pair. X = claw, R2/L2 = winch up/down.");
  rvrWake();
}

void loop() {
  if (!configured) { delay(100); return; }
  if (WINCH_BOARD) { winchLoop(); return; }

  handleSerial();      // main.py over USB
  handlePad();         // PS5: drive, claw, winch triggers
  updateClaw();
  maintainRadio();
  sendWinch();         // LoRa to LilyGO B
  delay(1);
}
#else
#error "Select Tools > Board > ESP32 + Bluepad32 Arduino > ESP32 Dev Module."
#endif
