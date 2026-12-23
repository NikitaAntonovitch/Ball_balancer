// iss lab3 - ball balancer, hand-written pid + built-in sensor calibration
// sharp ir -> A0, servo -> D9, standard Servo library only (no pid library)
// error = distance - center: negative = ball left, positive = ball right
// Serial Monitor: 9600 baud, line ending = Newline
//
// modes (send m to switch):
//   CAL mode : type distance in cm + Enter = record point, r = compute A/B, c = clear
//   RUN mode : p<val> i<val> d<val> = gains, f = flip direction, g = go/stop
//   examples : p2   i0.01   d8

#include <Servo.h>

// ================== CONFIG - EDIT FOR YOUR HARDWARE ==================
const uint8_t PIN_SENSOR = A0;
const uint8_t PIN_SERVO  = 9;
const uint8_t PIN_LED    = 13;

// calibration result: adc ~ A/d + B  ->  d = A / (adc - B)
// !! old values (points 11-30 cm). Recalibrate over your real track: m, type distances, r
float CAL_A = 4215.42f;
float CAL_B = 63.88f;
const float D_MIN = 10.0f;        // sensor blind zone (check your model)
const float D_MAX = 52.0f;        // beyond right stop (48 cm)

const float CENTER_CM   = 28.0f;  // target: sensor-to-ball at center
const float SERVO_LEVEL = 90.0f;  // measure: angle that makes platform level
const float SERVO_LIMIT = 15.0f;  // max tilt each way (deg), up to 20 if mechanics allow

int SERVO_DIR = 1;                // flip with 'f' if ball runs away from center

float kp = 2.0f, ki = 0.0f, kd = 8.0f;
const float I_LIMIT = 1.5f;
const float I_ZONE  = 3.0f;       // long track

const unsigned long LOOP_MS  = 40;    // sharp sensors update ~every 40 ms, do not go lower
const unsigned long PRINT_MS = 250;
const unsigned long BLINK_MS = 500;
const float SERVO_STEP = 10.0f;       // max servo change per loop (deg)
// =====================================================================

Servo tiltServo;
unsigned long tLoop = 0, tPrint = 0, tBlink = 0;
bool ledOn = false;
bool running = false;
bool calMode = false;
bool havePrev = false;
byte badCount = 0;
float integral = 0.0f, prevErr = 0.0f, curAngle = 0.0f;
float lastD = -1.0f, lastErr = 0.0f, lastU = 0.0f, lastAdc = 0.0f;
float dFilt = 0.0f, dSmooth = -1.0f;   // derivative filter, distance filter

// calibration data
float calDist[12], calAdc[12];
byte calN = 0;

// ---------- servo (microsecond output, finer than write(int)) ----------
void servoWriteAngle(float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  tiltServo.writeMicroseconds((int)(544.0f + deg * (2400.0f - 544.0f) / 180.0f));
}

void slewTo(float target) {
  if (target > curAngle + SERVO_STEP) target = curAngle + SERVO_STEP;
  if (target < curAngle - SERVO_STEP) target = curAngle - SERVO_STEP;
  if (target != curAngle) {
    servoWriteAngle(target);
    curAngle = target;
  }
}

void resetFilters() {
  integral = 0; prevErr = 0; havePrev = false;
  dFilt = 0; dSmooth = -1.0f; badCount = 0;
}

// ---------- sensor ----------
float readDistance() {
  long sum = 0;
  for (byte i = 0; i < 8; i++) sum += analogRead(PIN_SENSOR);
  float adc = (float)sum / 8.0f;
  lastAdc = adc;
  if (adc <= CAL_B + 1.0f) return -1.0f;
  float d = CAL_A / (adc - CAL_B);
  if (d < D_MIN || d > D_MAX) return -1.0f;
  return d;
}

float readAdcOnce() {                           // single read, only for calibration
  return (float)analogRead(PIN_SENSOR);
}

// ---------- pid ----------
float pidStep(float err) {
  float p = kp * err;
  float raw = havePrev ? (err - prevErr) : 0.0f;   // no d kick on first sample
  dFilt = 0.5f * dFilt + 0.5f * raw;               // lighter low-pass on derivative
  float d = kd * dFilt;
  float uPre = p + integral + d;
  bool deep = (uPre >  SERVO_LIMIT && err > 0) || (uPre < -SERVO_LIMIT && err < 0);
  if (!deep && fabs(err) < I_ZONE) {
    integral += ki * err;
    integral = constrain(integral, -I_LIMIT, I_LIMIT);
  }
  prevErr = err;
  havePrev = true;
  return constrain(p + integral + d, -SERVO_LIMIT, SERVO_LIMIT);
}

// ---------- serial: calibration mode ----------
void calibrationCmd() {
  char c = Serial.peek();
  if (c == 'c') {
    Serial.read(); calN = 0;
    Serial.println(F("points cleared"));
  } else if (c == 'r') {
    Serial.read();
    if (calN < 3) { Serial.println(F("need at least 3 points")); return; }
    float sx = 0, sy = 0, sxy = 0, sxx = 0;
    for (byte i = 0; i < calN; i++) {
      float x = 1.0f / calDist[i];
      sx += x; sy += calAdc[i]; sxy += x * calAdc[i]; sxx += x * x;
    }
    float den = calN * sxx - sx * sx;
    if (fabs(den) < 1e-9f) { Serial.println(F("bad data")); return; }
    float A = (calN * sxy - sx * sy) / den;
    float B = (sy - A * sx) / calN;
    Serial.print(F("float CAL_A = ")); Serial.print(A, 2); Serial.println(F("f;"));
    Serial.print(F("float CAL_B = ")); Serial.print(B, 2); Serial.println(F("f;"));
    if (A <= 0) {
      Serial.println(F("!! A must be > 0 (adc must fall as distance grows) - redo measurements"));
    } else {
      CAL_A = A; CAL_B = B;
      Serial.println(F("applied. paste the 2 lines above into the code to keep them. m = run mode"));
    }
  } else if ((c >= '0' && c <= '9') || c == '.') {
    float d = Serial.parseFloat();
    if (d < 1.0f || calN >= 12) { Serial.println(F("ignored")); return; }
    calDist[calN] = d;
    calAdc[calN] = readAdcOnce();
    calN++;
    Serial.print(F("point ")); Serial.print(calN); Serial.print(F(": "));
    Serial.print(d, 1); Serial.print(F(" cm -> adc "));
    Serial.println(calAdc[calN - 1], 1);
  } else {
    Serial.read();
  }
}

// ---------- serial: run mode ----------
void runCmd() {
  char c = Serial.read();
  switch (c) {
    case 'p': kp = Serial.parseFloat(); Serial.print(F("kp=")); Serial.println(kp, 4); break;
    case 'i': ki = Serial.parseFloat(); Serial.print(F("ki=")); Serial.println(ki, 4); break;
    case 'd': kd = Serial.parseFloat(); Serial.print(F("kd=")); Serial.println(kd, 4); break;
    case 'f': SERVO_DIR = -SERVO_DIR; Serial.print(F("dir=")); Serial.println(SERVO_DIR); break;
    case 'g':
      if (CAL_A <= 0.0f) { Serial.println(F("not calibrated - send m and calibrate first")); break; }
      running = !running;
      resetFilters();
      Serial.println(running ? F("GO") : F("STOP"));
      break;
  }
}

void serialCmd() {
  if (!Serial.available()) return;
  char c = Serial.peek();
  if (c == '\n' || c == '\r' || c == ' ') { Serial.read(); return; }
  if (c == 'm') {
    Serial.read();
    calMode = !calMode;
    running = false;
    resetFilters();
    Serial.println(calMode ? F("CAL MODE: type distance cm + Enter, r = result, c = clear, m = back")
                           : F("RUN MODE: p i d f g, m = calibration"));
    return;
  }
  if (calMode) calibrationCmd(); else runCmd();
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(9600);
  Serial.setTimeout(20);               // short: parseFloat blocks the loop
  pinMode(PIN_LED, OUTPUT);
  tiltServo.attach(PIN_SERVO);
  curAngle = SERVO_LEVEL;
  servoWriteAngle(SERVO_LEVEL);
  if (CAL_A == 0.0f) {
    calMode = true;
    Serial.println(F("not calibrated -> CAL MODE: type distance cm + Enter, r = result, c = clear, m = run mode"));
  } else {
    Serial.println(F("RUN MODE (control off): p i d f g, m = calibration"));
  }
}

void loop() {
  unsigned long now = millis();
  serialCmd();

  if (calMode) {
    if (now - tPrint >= 500) {
      tPrint = now;
      Serial.print(F("live adc=")); Serial.println(analogRead(PIN_SENSOR));
    }
  } else {
    if (now - tLoop >= LOOP_MS) {
      tLoop = now;
      float d = readDistance();
      if (d > 0) dSmooth = (dSmooth < 0) ? d : 0.4f * dSmooth + 0.6f * d;  // lighter smoothing
      d = (d > 0) ? dSmooth : -1.0f;
      lastD = d;

      if (!running) {
        integral = 0; havePrev = false; dFilt = 0; badCount = 0;
        lastErr = (d > 0) ? d - CENTER_CM : 0;     // show err even when stopped
        lastU = 0;
        slewTo(SERVO_LEVEL);
      } else if (d > 0) {
        badCount = 0;
        lastErr = d - CENTER_CM;
        lastU = pidStep(lastErr);
        slewTo(SERVO_LEVEL + SERVO_DIR * lastU);
      } else {
        // bad reading: keep last output briefly, then level out
        if (++badCount <= 5) {
          slewTo(SERVO_LEVEL + SERVO_DIR * lastU);
        } else {
          slewTo(SERVO_LEVEL);
          integral = 0; havePrev = false; dFilt = 0; dSmooth = -1.0f;
          badCount = 6;                            // avoid byte overflow
        }
      }
    }

    if (now - tPrint >= PRINT_MS) {
      tPrint = now;
      Serial.print(F("adc=")); Serial.print(lastAdc, 0);
      Serial.print(F(" d="));
      if (lastD > 0) { Serial.print(lastD, 1); Serial.print(F("cm")); }
      else Serial.print(F("bad"));
      Serial.print(F(" err=")); Serial.print(lastErr, 2);
      Serial.print(F(" u="));   Serial.print(lastU, 1);
      Serial.print(F(" run=")); Serial.println(running ? F("1") : F("0"));
    }
  }

  if (now - tBlink >= BLINK_MS) {
    tBlink = now;
    ledOn = !ledOn;
    digitalWrite(PIN_LED, ledOn);
  }
}
