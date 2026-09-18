// ============================================================================
//  rx_robot.ino  --  ROBOT RECEIVER (Waveshare ESP32-S3 Nano)
//  Receives ESP-NOW ControlPacket from the gamepad TX, drives TB6612 motors.
//  MANUAL mode: mixes drive/turn from the sticks.
//  AVOID  mode: ignores sticks, runs autonomous ToF obstacle avoidance.
//  No packet for HID_TIMEOUT_MS -> motors stop (failsafe).
// ============================================================================

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>

#define WIFI_CHANNEL   1
#define LINK_TIMEOUT_MS 300     // no packet this long -> stop

// Left motor wired/geared backwards -> flip its direction in software.
#define L_MOTOR_REVERSED true

// ---- Motor pins (TB6612FNG) ----
#define L_MOTOR_IN1 2
#define L_MOTOR_IN2 3
#define L_MOTOR_PWM 4
#define R_MOTOR_IN1 5
#define R_MOTOR_IN2 6
#define R_MOTOR_PWM 7
#define MOTOR_STBY  8

// ---- VL53L0X ----
#define DISTL_XSHUT 11
#define DISTR_XSHUT 12
#define DISTL_ADDRESS 0x30
#define DISTR_ADDRESS 0x31
#define I2C_SDA 21
#define I2C_SCL 22

const int PWM_FREQ = 20000;
const int PWM_RES  = 8;

// ---- shared packet (must match the TX sketch exactly) ----
typedef struct __attribute__((packed)) {
  int16_t drive;
  int16_t turn;
  uint8_t mode;    // 0 = manual, 1 = avoid
} ControlPacket;

volatile ControlPacket cmd = {0, 0, 0};
volatile uint32_t lastRx = 0;

Adafruit_VL53L0X distSensorL = Adafruit_VL53L0X();
Adafruit_VL53L0X distSensorR = Adafruit_VL53L0X();
bool distLok = false, distRok = false;
uint32_t lastDbg = 0;

// Smoothed distances (cm). Out-of-range is treated as "far" (400).
double smoothL = 400, smoothR = 400;

// ESP-NOW receive callback (core 3.x signature)
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == sizeof(ControlPacket)) {
    memcpy((void*)&cmd, data, sizeof(ControlPacket));
    lastRx = millis();
  }
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n=== Robot RX ===");

  setMotors();
  Wire.begin(I2C_SDA, I2C_SCL);
  scanI2C();          // what's actually on the bus at boot?
  setVL53L0X();
  scanI2C();          // after re-addressing, expect 0x30 and 0x31

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("espnow init failed"); while (true) delay(1000); }
  esp_now_register_recv_cb(onRecv);

  Serial.println("[RX] Ready, waiting for packets.");
}

void loop() {
  uint32_t now = millis();

  // Failsafe: link lost -> stop.
  if (now - lastRx > LINK_TIMEOUT_MS) {
    stopMotors();
    debug(now, "NO LINK");
    delay(5);
    return;
  }

  ControlPacket c;
  memcpy(&c, (const void*)&cmd, sizeof(ControlPacket)); // snapshot volatile

  if (c.mode == 0) {
    // MANUAL: arcade mix
    int left  = constrain(c.drive + c.turn, -255, 255);
    int right = constrain(c.drive - c.turn, -255, 255);
    motors(right, left);
    debug(now, "MANUAL");
  } else {
    avoidDrive();
    debug(now, "AVOID");
  }

  delay(2);
}

// ------------------------------------------------------------
//  Read + smooth both ToF sensors (call once per loop in AUTO).
// ------------------------------------------------------------
void updateToF() {
  double dL = readToF(distSensorL, distLok);
  double dR = readToF(distSensorR, distRok);
  if (dL < 0) dL = 400;   // out of range / absent -> far
  if (dR < 0) dR = 400;
  smoothL = 0.6 * smoothL + 0.4 * dL;   // exponential moving average
  smoothR = 0.6 * smoothR + 0.4 * dR;
}

// ------------------------------------------------------------
//  AVOID mode: non-blocking state machine, roam & steer around
//  obstacles without thrashing.
// ------------------------------------------------------------
enum AvoidState { A_CRUISE, A_BACKUP, A_TURN };

void avoidDrive() {
  const double NEAR = 18;      // cm: too close -> back up
  const double FAR  = 45;      // cm: start slowing / steering away
  const int CRUISE_SPD = 160;
  const int MIN_SPD    = 95;   // creep speed when close
  const int TURN_SPD   = 175;
  const int BACK_SPD   = 150;
  const uint32_t BACKUP_MS   = 350;
  const uint32_t TURN_MIN_MS = 220;   // commit to a turn at least this long
  const uint32_t TURN_MAX_MS = 1200;  // stuck -> back up again

  static AvoidState st = A_CRUISE;
  static uint32_t stStart = 0;
  static int turnDir = 1;             // +1 = spin right, -1 = spin left

  updateToF();
  uint32_t now = millis();
  double dmin = min(smoothL, smoothR);

  switch (st) {
    case A_CRUISE: {
      if (dmin < NEAR) {                       // wall dead ahead -> commit to backup
        turnDir = (smoothL >= smoothR) ? -1 : 1;  // turn toward the more open side
        st = A_BACKUP; stStart = now;
        motors(-BACK_SPD, -BACK_SPD);
        break;
      }
      // Forward speed eases down as we approach.
      int base = CRUISE_SPD;
      if (dmin < FAR)
        base = MIN_SPD + (int)((CRUISE_SPD - MIN_SPD) * (dmin - NEAR) / (FAR - NEAR));
      base = constrain(base, MIN_SPD, CRUISE_SPD);

      // Steer away from the closer side, proportional to the imbalance.
      int diff  = (int)(smoothR - smoothL);    // >0 => left closer => steer right
      int steer = constrain(diff * 3, -110, 110);
      int left  = constrain(base + steer, -255, 255);
      int right = constrain(base - steer, -255, 255);
      motors(right, left);
      break;
    }
    case A_BACKUP: {
      motors(-BACK_SPD, -BACK_SPD);
      if (now - stStart >= BACKUP_MS) { st = A_TURN; stStart = now; }
      break;
    }
    case A_TURN: {
      if (turnDir > 0) motors(-TURN_SPD, TURN_SPD);   // spin right
      else             motors(TURN_SPD, -TURN_SPD);   // spin left
      bool clear = dmin > FAR;
      if (now - stStart >= TURN_MIN_MS && clear)   st = A_CRUISE;
      else if (now - stStart >= TURN_MAX_MS) { st = A_BACKUP; stStart = now; } // corner escape
      break;
    }
  }
}

// ============================================================
//  Motor helpers
// ============================================================
void setMotors() {
  pinMode(L_MOTOR_IN1, OUTPUT); pinMode(L_MOTOR_IN2, OUTPUT);
  pinMode(R_MOTOR_IN1, OUTPUT); pinMode(R_MOTOR_IN2, OUTPUT);
  pinMode(MOTOR_STBY, OUTPUT);
  digitalWrite(MOTOR_STBY, HIGH);
  ledcAttach(L_MOTOR_PWM, PWM_FREQ, PWM_RES);
  ledcAttach(R_MOTOR_PWM, PWM_FREQ, PWM_RES);
}

void driveMotor(int in1, int in2, int pwmPin, int speed) {
  if (speed > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
    ledcWrite(pwmPin, speed);
  } else if (speed < 0) {
    digitalWrite(in1, LOW); digitalWrite(in2, HIGH);
    ledcWrite(pwmPin, -speed);
  } else {
    digitalWrite(in1, LOW); digitalWrite(in2, LOW);
    ledcWrite(pwmPin, 0);
  }
}

void motors(int right_speed, int left_speed) {
  if (L_MOTOR_REVERSED) left_speed = -left_speed;
  driveMotor(R_MOTOR_IN1, R_MOTOR_IN2, R_MOTOR_PWM, right_speed);
  driveMotor(L_MOTOR_IN1, L_MOTOR_IN2, L_MOTOR_PWM, left_speed);
}

void stopMotors() { motors(0, 0); }

// ============================================================
//  ToF helpers
// ============================================================
// Try begin() a few times - the sensor needs a moment after XSHUT rises.
bool beginToF(Adafruit_VL53L0X &s, uint8_t addr) {
  for (int i = 0; i < 5; i++) {
    if (s.begin(addr)) return true;
    delay(30);
  }
  return false;
}

void setVL53L0X() {
  pinMode(DISTL_XSHUT, OUTPUT); pinMode(DISTR_XSHUT, OUTPUT);

  // Both fully OFF, give them time to actually reset.
  digitalWrite(DISTL_XSHUT, LOW); digitalWrite(DISTR_XSHUT, LOW);
  delay(50);

  // Bring up LEFT alone, assign its address.
  digitalWrite(DISTL_XSHUT, HIGH);
  delay(50);
  distLok = beginToF(distSensorL, DISTL_ADDRESS);
  Serial.println(distLok ? "VL53L0X LEFT ok" : "VL53L0X LEFT FAILED (check GPIO11 XSHUT wire)");

  // Now bring up RIGHT, assign its address.
  digitalWrite(DISTR_XSHUT, HIGH);
  delay(50);
  distRok = beginToF(distSensorR, DISTR_ADDRESS);
  Serial.println(distRok ? "VL53L0X RIGHT ok" : "VL53L0X RIGHT FAILED (check GPIO12 XSHUT wire)");
}

// Quick I2C bus scan - prints every responding address.
void scanI2C() {
  Serial.print("I2C scan:");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print(" 0x"); Serial.print(a, HEX);
      found++;
    }
  }
  if (!found) Serial.print(" (nothing)");
  Serial.println();
}

double readToF(Adafruit_VL53L0X &s, bool ok) {
  if (!ok) return -1;
  VL53L0X_RangingMeasurementData_t m;
  s.rangingTest(&m, false);
  if (m.RangeStatus == 4 || m.RangeMilliMeter >= 8190) return -1;
  return m.RangeMilliMeter / 10.0;
}

void debug(uint32_t now, const char *tag) {
  if (now - lastDbg < 200) return;
  lastDbg = now;
  Serial.printf("[%s] drive=%4d turn=%4d mode=%u | L=%5.1f R=%5.1f cm\n",
                tag, cmd.drive, cmd.turn, cmd.mode, smoothL, smoothR);
}
