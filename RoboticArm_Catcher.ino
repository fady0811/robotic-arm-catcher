/*
  2-DOF Robotic Arm with Object Catcher
  ENGN101 - Sensors & Metrology

  Pin map (real circuit):
    A0  - 10k pot            -> Joint 1 (MG996R on D9)
    A1  - 10k pot            -> Joint 2 (MG996R on D10)
    D11 - SG90 catcher servo
    D13 - Ultrasonic TRIG (HC-SR04)
    D12 - Ultrasonic ECHO (HC-SR04)

  Servos are powered from the external 5V 5A supply.
  The supply GND must be connected to the Arduino GND.
*/

#include <Servo.h>

// ---------- Pins ----------
const int POT1_PIN    = A0;
const int POT2_PIN    = A1;
const int JOINT1_PIN  = 9;
const int JOINT2_PIN  = 10;
const int CATCHER_PIN = 11;
const int TRIG_PIN    = 13;
const int ECHO_PIN    = 12;

// ---------- Settings (tune these) ----------
const int JOINT1_MIN = 0, JOINT1_MAX = 180;   // joint 1 travel limits (deg)
const int JOINT2_MIN = 0, JOINT2_MAX = 180;   // joint 2 travel limits (deg)
const int CATCHER_OPEN   = 90;                // catcher open angle (deg)
const int CATCHER_CLOSED = 10;                // catcher closed angle (deg)
const float CATCH_DISTANCE_CM   = 8.0;        // close catcher when object is closer than this
const float RELEASE_DISTANCE_CM = 12.0;       // open again only when object is farther than this
const int   CONFIRM_READINGS    = 2;          // close readings in a row needed to catch
const int   RELEASE_READINGS    = 10;         // far readings in a row needed to release
const unsigned long HOLD_TIME_MS    = 3000;   // keep object held at least this long
const unsigned long ECHO_TIMEOUT_US = 30000;  // max wait for echo (~5 m)
const unsigned long PING_INTERVAL_MS = 40;    // time between ultrasonic pings
const int   DEADBAND  = 2;                    // ignore pot jitter smaller than this (deg)
const float SMOOTHING = 0.2;                  // 0..1, lower = smoother/slower movement

Servo joint1, joint2, catcher;

float j1Pos = 90, j2Pos = 90;    // smoothed joint positions
int   j1Last = -1, j2Last = -1;  // last angles written to servos
bool  holding = false;
unsigned long closedAt = 0;
unsigned long lastPing = 0;
float dist = -1;                 // latest distance (cm), -1 = no echo
int   closeCount = 0;            // close readings in a row
int   farCount = 0;              // far readings in a row while holding

// Average 4 readings to reduce pot noise, then map to an angle
int readPotAngle(int pin, int minDeg, int maxDeg) {
  long sum = 0;
  for (int i = 0; i < 4; i++) sum += analogRead(pin);
  return map(sum / 4, 0, 1023, minDeg, maxDeg);
}

// Read HC-SR04 distance in cm. Returns -1 if no echo.
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) return -1;
  float cm = duration * 0.0343 / 2.0;  // speed of sound = 0.0343 cm/us
  if (cm > 400) return -1;             // outside HC-SR04 range
  // Under 2 cm is not accurate, but it still means "very close", so keep it
  return cm;
}

void setup() {
  Serial.begin(9600);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  joint1.attach(JOINT1_PIN);
  joint2.attach(JOINT2_PIN);
  catcher.attach(CATCHER_PIN);

  // Start at the current pot positions so the arm doesn't jump
  j1Pos = readPotAngle(POT1_PIN, JOINT1_MIN, JOINT1_MAX);
  j2Pos = readPotAngle(POT2_PIN, JOINT2_MIN, JOINT2_MAX);
  joint1.write((int)j1Pos);
  joint2.write((int)j2Pos);
  catcher.write(CATCHER_OPEN);

  Serial.println("Robotic arm ready");
}

void loop() {
  // ----- Joints follow the pots (smoothed) -----
  int t1 = readPotAngle(POT1_PIN, JOINT1_MIN, JOINT1_MAX);
  int t2 = readPotAngle(POT2_PIN, JOINT2_MIN, JOINT2_MAX);
  j1Pos += (t1 - j1Pos) * SMOOTHING;
  j2Pos += (t2 - j2Pos) * SMOOTHING;

  int a1 = (int)(j1Pos + 0.5);
  int a2 = (int)(j2Pos + 0.5);
  if (abs(a1 - j1Last) >= DEADBAND) { joint1.write(a1); j1Last = a1; }
  if (abs(a2 - j2Last) >= DEADBAND) { joint2.write(a2); j2Last = a2; }

  // ----- Ultrasonic: one ping every PING_INTERVAL_MS -----
  if (millis() - lastPing >= PING_INTERVAL_MS) {
    lastPing = millis();
    dist = readDistanceCm();

    bool objectClose = (dist > 0 && dist < CATCH_DISTANCE_CM);
    bool objectFar   = (dist < 0 || dist > RELEASE_DISTANCE_CM);
    closeCount = objectClose ? min(closeCount + 1, CONFIRM_READINGS) : 0;
    farCount   = (objectFar && holding) ? min(farCount + 1, RELEASE_READINGS) : 0;

    if (closeCount >= CONFIRM_READINGS && !holding) {
      catcher.write(CATCHER_CLOSED);
      holding = true;
      closedAt = millis();
      Serial.println(">> Object detected - catcher CLOSED");
    }
    else if (holding && farCount >= RELEASE_READINGS && millis() - closedAt >= HOLD_TIME_MS) {
      catcher.write(CATCHER_OPEN);
      holding = false;
      Serial.println(">> Object gone - catcher OPEN");
    }
  }

  // ----- Debug output (Serial Monitor at 9600 baud) -----
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 250) {
    lastPrint = millis();
    Serial.print("J1: "); Serial.print(a1);
    Serial.print("  J2: "); Serial.print(a2);
    Serial.print("  Dist: ");
    if (dist < 0) Serial.print("---"); else Serial.print(dist, 1);
    Serial.print(" cm  Catcher: ");
    Serial.println(holding ? "CLOSED" : "OPEN");
  }

  delay(10);
}
