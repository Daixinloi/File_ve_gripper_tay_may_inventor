S#include <Arduino.h>
#include <ESP32Servo.h>

// =====================================================
// 1. KHAI BÁO 6 KÊNH TAY CẦM RC
// =====================================================
#define RC_CHANNELS 6
const uint8_t RX_PIN[RC_CHANNELS] = { 35, 34, 32, 33, 36, 39 };

#define RX_MIN            1000
#define RX_CENTER         1500
#define RX_MAX            2000
#define RX_VALID_MIN      900
#define RX_VALID_MAX      2150
#define SIGNAL_TIMEOUT_US 250000UL

#define STEPPER_DEADBAND  40
#define SERVO_DEADBAND    55

// =====================================================
// 2. KHAI BÁO CHÂN NEMA + DRV8825 (NÂNG VAI - SHOULDER PITCH)
// =====================================================
#define NEMA_STEP         25
#define NEMA_DIR          26
#define NEMA_EN           27
#define NEMA_LIMIT_FWD    21
#define NEMA_LIMIT_REV    22

#define NEMA_MIN_INTERVAL 800UL
#define NEMA_MAX_INTERVAL 4000UL

// =====================================================
// 3. KHAI BÁO CHÂN 28BYJ-48 + ULN2003 (XOAY ĐẾ - BASE YAW)
// =====================================================
#define BYJ_IN1           16
#define BYJ_IN2           17
#define BYJ_IN3           18
#define BYJ_IN4           19
#define BYJ_LIMIT_FWD     23
#define BYJ_LIMIT_REV     13

#define BYJ_MIN_INTERVAL  2500UL
#define BYJ_MAX_INTERVAL  10000UL

const uint8_t halfStepSequence[8] = {
  0b1000, 0b1100, 0b0100, 0b0110,
  0b0010, 0b0011, 0b0001, 0b1001
};

// =====================================================
// 4. KHAI BÁO 4 SERVO (ĐỒNG BỘ THỨ TỰ VỚI PYTHON GUI)
// =====================================================
// Index 0 (GPIO 4):  Kẹp gripper       (0-180, init 32)
// Index 1 (GPIO 5):  Xoay trục gripper (0-180, init 15)
// Index 2 (GPIO 14): Đĩa khuỷu 2       (0-180, init 99)
// Index 3 (GPIO 15): Đĩa khuỷu 1       (38-100, init 41)
#define SERVO_COUNT 4
const uint8_t SERVO_PIN[SERVO_COUNT] = { 4, 5, 14, 15 };
const int SERVO_MIN[SERVO_COUNT]     = { 0, 0, 0, 0 };
const int SERVO_MAX[SERVO_COUNT]     = { 180, 180, 180, 180 };

int servoStart[SERVO_COUNT]          = { 10, 84, 130, 100 };
int servoHoming[SERVO_COUNT]         = { 10, 84, 130, 100 };
int servoCurrent[SERVO_COUNT]        = { 10, 84, 130, 100 };

// Ramp goc co gioi han van toc/gia toc; khong can PID vi SG90 khong phan hoi goc ra Arduino.
float servoTargetAngle[SERVO_COUNT]  = { 10, 84, 130, 100 };
float servoPosition[SERVO_COUNT]     = { 10, 84, 130, 100 };
float servoVelocity[SERVO_COUNT]     = { 0, 0, 0, 0 };
uint32_t lastServoUpdateUs[SERVO_COUNT] = { 0, 0, 0, 0 };

const float SERVO_MAX_SPEED_DPS = 90.0f;
const float SERVO_ACCEL_DPS2    = 300.0f;
const float RC_SERVO_MAX_SPEED_DPS = 90.0f;

Servo servo[SERVO_COUNT];
uint32_t lastServoStepMs[SERVO_COUNT] = { 0, 0, 0, 0 };
bool isHoming = false;

// =====================================================
// 5. NGẮT ĐỌC XUNG + BỘ LỌC TRUNG VỊ 3 MẪU
// =====================================================
volatile uint32_t riseTime[RC_CHANNELS]   = { 0 };
volatile uint16_t rawHist[RC_CHANNELS][3] = {
  {1500, 1500, 1500}, {1500, 1500, 1500}, {1500, 1500, 1500},
  {1500, 1500, 1500}, {1500, 1500, 1500}, {1500, 1500, 1500}
};
volatile uint8_t  histIdx[RC_CHANNELS]    = { 0 };
volatile uint16_t rxPulse[RC_CHANNELS]    = { 1500, 1500, 1500, 1500, 1500, 1500 };
volatile uint32_t lastSignal[RC_CHANNELS] = { 0 };

portMUX_TYPE rcMux = portMUX_INITIALIZER_UNLOCKED;

inline uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

void IRAM_ATTR handleReceiver(uint8_t ch) {
  uint32_t now = micros();
  portENTER_CRITICAL_ISR(&rcMux);
  if (digitalRead(RX_PIN[ch])) {
    riseTime[ch] = now;
  } else {
    uint32_t width = now - riseTime[ch];
    if (width >= RX_VALID_MIN && width <= RX_VALID_MAX) {
      uint8_t idx = histIdx[ch];
      rawHist[ch][idx] = (uint16_t)width;
      histIdx[ch] = (idx + 1) % 3;
      rxPulse[ch] = median3(rawHist[ch][0], rawHist[ch][1], rawHist[ch][2]);
      lastSignal[ch] = now;
    }
  }
  portEXIT_CRITICAL_ISR(&rcMux);
}

void IRAM_ATTR rxISR0() { handleReceiver(0); }
void IRAM_ATTR rxISR1() { handleReceiver(1); }
void IRAM_ATTR rxISR2() { handleReceiver(2); }
void IRAM_ATTR rxISR3() { handleReceiver(3); }
void IRAM_ATTR rxISR4() { handleReceiver(4); }
void IRAM_ATTR rxISR5() { handleReceiver(5); }

typedef void (*ISRFunction)();
ISRFunction rxISR[RC_CHANNELS] = { rxISR0, rxISR1, rxISR2, rxISR3, rxISR4, rxISR5 };

uint16_t pulse[RC_CHANNELS];
float    filteredPulse[RC_CHANNELS] = { 1500, 1500, 1500, 1500, 1500, 1500 };
uint32_t sigTime[RC_CHANNELS];
bool     signalOK[RC_CHANNELS];

uint32_t lastNemaStepUs = 0;
int32_t  nemaSteps      = 0;
int      byjStepIndex   = 0;
uint32_t lastByjStepUs  = 0;
int32_t  byjSteps       = 0;
uint32_t lastPrintMs    = 0;

// --- BIẾN ĐIỀU KHIỂN QUA USB, POSE & GHI CHU TRÌNH ---
bool     usbModeActive   = false;
bool     poseModeActive  = false;
int32_t  targetNemaSteps = 0;
int32_t  targetByjSteps  = 0;

bool     isRecordingCycle = false;
uint32_t recordStartMs    = 0;
uint32_t lastCycleSampleMs = 0;

uint32_t lastUsbCmdMs   = 0;
int      usbNemaPulse   = 1500;
int      usbByjPulse    = 1500;
int      usbServoTarget[SERVO_COUNT] = { 32, 15, 99, 41 };
#define  USB_TIMEOUT_MS 1000UL

void writeBYJ(uint8_t pattern) {
  digitalWrite(BYJ_IN1, bitRead(pattern, 3));
  digitalWrite(BYJ_IN2, bitRead(pattern, 2));
  digitalWrite(BYJ_IN3, bitRead(pattern, 1));
  digitalWrite(BYJ_IN4, bitRead(pattern, 0));
}

// =====================================================
// 5.1. QUÁ TRÌNH HOMING 2 CHIỀU (CÔNG TẮC NC -> CHẠM LÀ HIGH)
// =====================================================
void runHoming() {
  Serial.println("STAT|HOMING_START: Dang thu gon servo an toan...");
  isHoming = true;
  poseModeActive = false;

  // Đưa đúng 4 servo về tư thế thu gọn an toàn khi Homing
  for (int i = 0; i < SERVO_COUNT; i++) {
    int safeAngle = constrain(servoHoming[i], SERVO_MIN[i], SERVO_MAX[i]);
    servoCurrent[i] = safeAngle;
    servoPosition[i] = (float)safeAngle;
    servoTargetAngle[i] = (float)safeAngle;
    servoVelocity[i] = 0.0f;
    usbServoTarget[i] = safeAngle;
    servo[i].write(safeAngle);
    delay(120);
  }
  delay(400);

  // --- GIAI ĐOẠN 1: DÒ 2 ĐẦU CÔNG TẮC NEMA (NÂNG VAI) ---
  Serial.println("STAT|HOMING: NEMA dang quay do cong tac REV...");
  digitalWrite(NEMA_DIR, LOW);
  uint32_t tStart = millis();
  while (millis() - tStart < 12000) {
    if (digitalRead(NEMA_LIMIT_REV) == HIGH) break; // NC hở mạch -> HIGH
    digitalWrite(NEMA_STEP, HIGH);
    delayMicroseconds(10);
    digitalWrite(NEMA_STEP, LOW);
    delayMicroseconds(1600);
  }
  delay(200);

  // Lùi khỏi công tắc REV
  digitalWrite(NEMA_DIR, HIGH);
  for (int i = 0; i < 60; i++) {
    digitalWrite(NEMA_STEP, HIGH);
    delayMicroseconds(10);
    digitalWrite(NEMA_STEP, LOW);
    delayMicroseconds(2000);
  }
  delay(200);

  // Quay sang FWD để đếm tổng số bước hành trình
  Serial.println("STAT|HOMING: NEMA dang quay sang FWD de do vung lam viec...");
  digitalWrite(NEMA_DIR, HIGH);
  int32_t nemaTotalRange = 0;
  tStart = millis();
  while (millis() - tStart < 25000) {
    if (digitalRead(NEMA_LIMIT_FWD) == HIGH) break; // NC hở mạch -> HIGH
    digitalWrite(NEMA_STEP, HIGH);
    delayMicroseconds(10);
    digitalWrite(NEMA_STEP, LOW);
    delayMicroseconds(1600);
    nemaTotalRange++;
  }
  delay(200);

  // Lùi khỏi công tắc FWD
  digitalWrite(NEMA_DIR, LOW);
  for (int i = 0; i < 60; i++) {
    digitalWrite(NEMA_STEP, HIGH);
    delayMicroseconds(10);
    digitalWrite(NEMA_STEP, LOW);
    delayMicroseconds(2000);
  }
  delay(200);

  // Quay về chính giữa NEMA
  int32_t nemaCenterSteps = (nemaTotalRange > 120) ? (nemaTotalRange / 2) : 500;
  Serial.printf("STAT|HOMING: Tong buoc NEMA = %ld. Ve giua (%ld buoc)...\n",
                nemaTotalRange, nemaCenterSteps);
  digitalWrite(NEMA_DIR, LOW);
  for (int32_t i = 0; i < nemaCenterSteps; i++) {
    digitalWrite(NEMA_STEP, HIGH);
    delayMicroseconds(10);
    digitalWrite(NEMA_STEP, LOW);
    delayMicroseconds(1600);
  }
  nemaSteps = 0;
  targetNemaSteps = 0;
  delay(300);

  // --- GIAI ĐOẠN 2: DÒ 2 ĐẦU CÔNG TẮC 28BYJ-48 (XOAY ĐẾ) ---
  Serial.println("STAT|HOMING: 28BYJ dang quay do cong tac REV...");
  int byjIdx = 0;
  tStart = millis();
  while (millis() - tStart < 15000) {
    if (digitalRead(BYJ_LIMIT_REV) == HIGH) break; // NC hở mạch -> HIGH
    byjIdx = (byjIdx - 1 + 8) % 8;
    writeBYJ(halfStepSequence[byjIdx]);
    delayMicroseconds(3000);
  }
  writeBYJ(0);
  delay(200);

  // Lùi khỏi công tắc REV
  for (int i = 0; i < 40; i++) {
    byjIdx = (byjIdx + 1) % 8;
    writeBYJ(halfStepSequence[byjIdx]);
    delayMicroseconds(3500);
  }
  writeBYJ(0);
  delay(200);

  // Quay sang FWD đếm tổng bước
  Serial.println("STAT|HOMING: 28BYJ dang quay sang FWD de do vung lam viec...");
  int32_t byjTotalRange = 0;
  tStart = millis();
  while (millis() - tStart < 30000) {
    if (digitalRead(BYJ_LIMIT_FWD) == HIGH) break; // NC hở mạch -> HIGH
    byjIdx = (byjIdx + 1) % 8;
    writeBYJ(halfStepSequence[byjIdx]);
    delayMicroseconds(3000);
    byjTotalRange++;
  }
  writeBYJ(0);
  delay(200);

  // Lùi khỏi công tắc FWD
  for (int i = 0; i < 40; i++) {
    byjIdx = (byjIdx - 1 + 8) % 8;
    writeBYJ(halfStepSequence[byjIdx]);
    delayMicroseconds(3500);
  }
  writeBYJ(0);
  delay(200);

  // Quay về chính giữa 28BYJ
  int32_t byjCenterSteps = (byjTotalRange > 80) ? (byjTotalRange / 2) : 400;
  Serial.printf("STAT|HOMING: Tong buoc 28BYJ = %ld. Ve giua (%ld buoc)...\n",
                byjTotalRange, byjCenterSteps);
  for (int32_t i = 0; i < byjCenterSteps; i++) {
    byjIdx = (byjIdx - 1 + 8) % 8;
    writeBYJ(halfStepSequence[byjIdx]);
    delayMicroseconds(3000);
  }
  writeBYJ(0);
  byjSteps = 0;
  targetByjSteps = 0;
  byjStepIndex = byjIdx;
  delay(300);

  // --- GIAI ĐOẠN 3: ĐƯA SERVO VỀ VỊ TRÍ START ---
  for (int i = 0; i < SERVO_COUNT; i++) {
    int startAngle = constrain(servoStart[i], SERVO_MIN[i], SERVO_MAX[i]);
    servoCurrent[i] = startAngle;
    servoPosition[i] = (float)startAngle;
    servoTargetAngle[i] = (float)startAngle;
    servoVelocity[i] = 0.0f;
    usbServoTarget[i] = startAngle;
    servo[i].write(startAngle);
    delay(120);
  }

  isHoming = false;
  Serial.printf("STAT|HOMED_OK|NEMA:0|BYJ:0|S:%d,%d,%d,%d\n",
                servoCurrent[0], servoCurrent[1], servoCurrent[2], servoCurrent[3]);
}

// =====================================================
// 6. ĐỌC DỮ LIỆU TỪ USB SERIAL (HỖ TRỢ ĐỦ LỆNH PYTHON)
// =====================================================
int parseCSV(const String &payload, int32_t *outVals, int maxCount) {
  int idx = 0;
  int start = 0;
  while (idx < maxCount) {
    int comma = payload.indexOf(',', start);
    if (comma == -1) {
      if (start < (int)payload.length()) {
        outVals[idx++] = payload.substring(start).toInt();
      }
      break;
    }
    outVals[idx++] = payload.substring(start, comma).toInt();
    start = comma + 1;
  }
  return idx;
}

void readUSB() {
  while (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() == 0) continue;

    // 1. Lệnh HOME hoặc HOME:s0,s1,s2,s3,h0,h1,h2,h3
    if (cmd == "HOME" || cmd == "HOMING" || cmd.startsWith("HOME:")) {
      if (cmd.startsWith("HOME:")) {
        int32_t angles[8];
        if (parseCSV(cmd.substring(5), angles, 8) == 8) {
          for (int i = 0; i < SERVO_COUNT; i++) {
            servoStart[i]  = constrain((int)angles[i], SERVO_MIN[i], SERVO_MAX[i]);
            servoHoming[i] = constrain((int)angles[i + 4], SERVO_MIN[i], SERVO_MAX[i]);
          }
        }
      }
      runHoming();
      return;
    }

    // 2. Dừng khẩn cấp / Trả quyền RC
    if (cmd == "STOP") {
      usbModeActive = false;
      poseModeActive = false;
      usbNemaPulse = 1500;
      usbByjPulse = 1500;
      if (isRecordingCycle) {
        isRecordingCycle = false;
        Serial.printf("CYCLE|END|%lu|0\n", millis() - recordStartMs);
      }
      return;
    }

    // 3. Ghi chu trình thời gian thực
    if (cmd == "CYCLE:START") {
      isRecordingCycle = true;
      recordStartMs = millis();
      lastCycleSampleMs = 0;
      return;
    }

    if (cmd == "CYCLE:STOP") {
      isRecordingCycle = false;
      Serial.printf("CYCLE|END|%lu|0\n", millis() - recordStartMs);
      return;
    }

    // 4. Dừng phát chu trình
    if (cmd == "POSE:STOP") {
      poseModeActive = false;
      usbNemaPulse = 1500;
      usbByjPulse = 1500;
      return;
    }

    // 5. Chạy tới tọa độ bước tuyệt đối: POSE:nemaSteps,byjSteps,s0,s1,s2,s3
    if (cmd.startsWith("POSE:")) {
      int32_t vals[6];
      if (parseCSV(cmd.substring(5), vals, 6) == 6) {
        targetNemaSteps = vals[0];
        targetByjSteps  = vals[1];
        for (int i = 0; i < SERVO_COUNT; i++) {
          usbServoTarget[i] = constrain((int)vals[i + 2], SERVO_MIN[i], SERVO_MAX[i]);
        }
        usbModeActive  = true;
        poseModeActive = true;
        lastUsbCmdMs   = millis();
      }
      return;
    }

    // 6. Điều khiển tốc độ trực tiếp qua thanh trượt: USB:nemaPulse,byjPulse,s0,s1,s2,s3
    if (cmd.startsWith("USB:")) {
      int32_t vals[6];
      if (parseCSV(cmd.substring(4), vals, 6) == 6) {
        poseModeActive = false;
        usbNemaPulse   = constrain((int)vals[0], RX_MIN, RX_MAX);
        usbByjPulse    = constrain((int)vals[1], RX_MIN, RX_MAX);
        for (int i = 0; i < SERVO_COUNT; i++) {
          usbServoTarget[i] = constrain((int)vals[i + 2], SERVO_MIN[i], SERVO_MAX[i]);
        }
        usbModeActive = true;
        lastUsbCmdMs  = millis();
      }
    }
  }

  // Timeout an toàn khi mất kết nối USB (chỉ áp dụng cho chế độ kéo thanh trượt tốc độ)
  if (usbModeActive && !poseModeActive && (millis() - lastUsbCmdMs > USB_TIMEOUT_MS)) {
    usbNemaPulse = 1500;
    usbByjPulse  = 1500;
  }
}

// =====================================================
// 7. ĐỌC VÀ LÀM MƯỢT DỮ LIỆU TAY CẦM RC
// =====================================================
void readReceiver() {
  portENTER_CRITICAL(&rcMux);
  for (int i = 0; i < RC_CHANNELS; i++) {
    pulse[i]   = rxPulse[i];
    sigTime[i] = lastSignal[i];
  }
  portEXIT_CRITICAL(&rcMux);

  uint32_t nowUs = micros();
  for (int i = 0; i < RC_CHANNELS; i++) {
    signalOK[i] = (sigTime[i] != 0) &&
                  ((uint32_t)(nowUs - sigTime[i]) < SIGNAL_TIMEOUT_US) &&
                  (pulse[i] >= RX_VALID_MIN) && (pulse[i] <= RX_VALID_MAX);

    if (signalOK[i]) {
      filteredPulse[i] = filteredPulse[i] * 0.75f + (float)pulse[i] * 0.25f;
    } else {
      filteredPulse[i] = RX_CENTER;
    }
  }
}

// =====================================================
// 8. ĐIỀU KHIỂN NEMA (KÊNH 1 - CÔNG TẮC NC)
// =====================================================
void updateNEMA() {
  uint32_t nowUs = micros();
  bool limFwd = (digitalRead(NEMA_LIMIT_FWD) == HIGH); // NC chạm -> HIGH
  bool limRev = (digitalRead(NEMA_LIMIT_REV) == HIGH); // NC chạm -> HIGH

  bool moving = false;
  bool dir = LOW;
  uint32_t stepInterval = NEMA_MAX_INTERVAL;

  if (poseModeActive) {
    int32_t diff = targetNemaSteps - nemaSteps;
    if (diff > 0 && !limFwd) {
      dir = HIGH;
      moving = true;
      stepInterval = (abs(diff) > 120) ? 1100UL : 2200UL;
    } else if (diff < 0 && !limRev) {
      dir = LOW;
      moving = true;
      stepInterval = (abs(diff) > 120) ? 1100UL : 2200UL;
    }
  } else {
    int currentInput = usbModeActive ? usbNemaPulse : (int)round(filteredPulse[0]);
    bool activeOK    = usbModeActive ? true : signalOK[0];
    int error = currentInput - RX_CENTER;

    if (activeOK && abs(error) > STEPPER_DEADBAND) {
      if (error > STEPPER_DEADBAND && !limFwd) {
        dir = HIGH;
        moving = true;
        int v = constrain(error, STEPPER_DEADBAND, RX_MAX - RX_CENTER);
        stepInterval = map(v, STEPPER_DEADBAND, RX_MAX - RX_CENTER, NEMA_MAX_INTERVAL, NEMA_MIN_INTERVAL);
      } else if (error < -STEPPER_DEADBAND && !limRev) {
        dir = LOW;
        moving = true;
        int v = constrain(-error, STEPPER_DEADBAND, RX_CENTER - RX_MIN);
        stepInterval = map(v, STEPPER_DEADBAND, RX_CENTER - RX_MIN, NEMA_MAX_INTERVAL, NEMA_MIN_INTERVAL);
      }
    }
  }

  if (moving && (uint32_t)(nowUs - lastNemaStepUs) >= stepInterval) {
    digitalWrite(NEMA_DIR, dir);
    digitalWrite(NEMA_STEP, HIGH);
    delayMicroseconds(10);
    digitalWrite(NEMA_STEP, LOW);
    lastNemaStepUs = nowUs;
    nemaSteps += (dir == HIGH) ? 1 : -1;
  }
}

// =====================================================
// 9. ĐIỀU KHIỂN 28BYJ-48 (KÊNH 2 - CÔNG TẮC NC)
// =====================================================
void update28BYJ() {
  uint32_t nowUs = micros();
  bool limFwd = (digitalRead(BYJ_LIMIT_FWD) == HIGH); // NC chạm -> HIGH
  bool limRev = (digitalRead(BYJ_LIMIT_REV) == HIGH); // NC chạm -> HIGH

  bool moving = false;
  bool dir = LOW;
  uint32_t stepInterval = BYJ_MAX_INTERVAL;

  if (poseModeActive) {
    int32_t diff = targetByjSteps - byjSteps;
    if (diff > 0 && !limFwd) {
      dir = HIGH;
      moving = true;
      stepInterval = (abs(diff) > 60) ? 2800UL : 4500UL;
    } else if (diff < 0 && !limRev) {
      dir = LOW;
      moving = true;
      stepInterval = (abs(diff) > 60) ? 2800UL : 4500UL;
    }
  } else {
    int currentInput = usbModeActive ? usbByjPulse : (int)round(filteredPulse[1]);
    bool activeOK    = usbModeActive ? true : signalOK[1];
    int error = currentInput - RX_CENTER;

    if (activeOK && abs(error) > STEPPER_DEADBAND) {
      if (error > STEPPER_DEADBAND && !limFwd) {
        dir = HIGH;
        moving = true;
        int v = constrain(error, STEPPER_DEADBAND, RX_MAX - RX_CENTER);
        stepInterval = map(v, STEPPER_DEADBAND, RX_MAX - RX_CENTER, BYJ_MAX_INTERVAL, BYJ_MIN_INTERVAL);
      } else if (error < -STEPPER_DEADBAND && !limRev) {
        dir = LOW;
        moving = true;
        int v = constrain(-error, STEPPER_DEADBAND, RX_CENTER - RX_MIN);
        stepInterval = map(v, STEPPER_DEADBAND, RX_CENTER - RX_MIN, BYJ_MAX_INTERVAL, BYJ_MIN_INTERVAL);
      }
    }
  }

  if (moving) {
    if ((uint32_t)(nowUs - lastByjStepUs) >= stepInterval) {
      byjStepIndex += (dir == HIGH) ? 1 : -1;
      byjSteps     += (dir == HIGH) ? 1 : -1;
      if (byjStepIndex > 7) byjStepIndex = 0;
      if (byjStepIndex < 0) byjStepIndex = 7;
      writeBYJ(halfStepSequence[byjStepIndex]);
      lastByjStepUs = nowUs;
    }
  } else {
    writeBYJ(0);
  }
}

// =====================================================
// 10. ĐIỀU KHIỂN 4 SERVO (MƯỢT TỪNG ĐỘ MỘT)
// =====================================================
void updateServos() {
  uint32_t nowUs = micros();

  for (int i = 0; i < SERVO_COUNT; i++) {
    uint32_t elapsedUs = nowUs - lastServoUpdateUs[i];
    if (lastServoUpdateUs[i] == 0) {
      lastServoUpdateUs[i] = nowUs;
      continue;
    }
    lastServoUpdateUs[i] = nowUs;

    float dt = elapsedUs * 0.000001f;
    if (dt > 0.05f) dt = 0.05f;
    if (dt <= 0.0f) continue;

    if (usbModeActive) {
      servoTargetAngle[i] = (float)constrain(usbServoTarget[i], SERVO_MIN[i], SERVO_MAX[i]);
    } else {
      // RC van la dieu khien jog: giu can thi chay, tha can thi dung.
      int ch = i + 2;
      float commandedSpeed = 0.0f;
      if (signalOK[ch]) {
        int error = (int)round(filteredPulse[ch]) - RX_CENTER;
        if (abs(error) > SERVO_DEADBAND) {
          float magnitude = (float)(abs(error) - SERVO_DEADBAND) /
                            (float)(RX_MAX - RX_CENTER - SERVO_DEADBAND);
          if (magnitude > 1.0f) magnitude = 1.0f;
          commandedSpeed = (error > 0 ? 1.0f : -1.0f) * magnitude * RC_SERVO_MAX_SPEED_DPS;
        }
      }
      servoTargetAngle[i] += commandedSpeed * dt;
      servoTargetAngle[i] = constrain(servoTargetAngle[i], (float)SERVO_MIN[i], (float)SERVO_MAX[i]);
    }

    // Profile tang/giam toc va phanh theo khoang cach con lai.
    float errorAngle = servoTargetAngle[i] - servoPosition[i];
    float stoppingSpeed = sqrtf(2.0f * SERVO_ACCEL_DPS2 * fabsf(errorAngle));
    float desiredSpeed = 0.0f;
    if (fabsf(errorAngle) > 0.02f) {
      desiredSpeed = (errorAngle > 0.0f ? 1.0f : -1.0f) *
                     fminf(SERVO_MAX_SPEED_DPS, stoppingSpeed);
    }

    float maxVelocityChange = SERVO_ACCEL_DPS2 * dt;
    float velocityChange = desiredSpeed - servoVelocity[i];
    if (velocityChange > maxVelocityChange) velocityChange = maxVelocityChange;
    if (velocityChange < -maxVelocityChange) velocityChange = -maxVelocityChange;
    servoVelocity[i] += velocityChange;

    float nextPosition = servoPosition[i] + servoVelocity[i] * dt;
    if ((errorAngle >= 0.0f && nextPosition >= servoTargetAngle[i]) ||
        (errorAngle <= 0.0f && nextPosition <= servoTargetAngle[i])) {
      nextPosition = servoTargetAngle[i];
      servoVelocity[i] = 0.0f;
    }
    servoPosition[i] = constrain(nextPosition, (float)SERVO_MIN[i], (float)SERVO_MAX[i]);

    int outputAngle = (int)roundf(servoPosition[i]);
    if (outputAngle != servoCurrent[i]) {
      servoCurrent[i] = outputAngle;
      servo[i].write(outputAngle);
    }
  }
}
// =====================================================
// 11. SETUP & LOOP
// =====================================================
void setup() {
  Serial.setRxBufferSize(1024);
  Serial.begin(115200);
  Serial.setTimeout(10);
  delay(200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  for (int i = 0; i < SERVO_COUNT; i++) {
    servo[i].setPeriodHertz(50);
    servo[i].attach(SERVO_PIN[i], 500, 2500);
    servo[i].write(servoCurrent[i]);
  }

  for (int i = 0; i < RC_CHANNELS; i++) {
    if (RX_PIN[i] >= 34) pinMode(RX_PIN[i], INPUT);
    else pinMode(RX_PIN[i], INPUT_PULLDOWN);
    attachInterrupt(digitalPinToInterrupt(RX_PIN[i]), rxISR[i], CHANGE);
  }

  pinMode(NEMA_STEP, OUTPUT);
  pinMode(NEMA_DIR, OUTPUT);
  pinMode(NEMA_EN, OUTPUT);
  digitalWrite(NEMA_STEP, LOW);
  digitalWrite(NEMA_DIR, LOW);
  digitalWrite(NEMA_EN, LOW);

  pinMode(BYJ_IN1, OUTPUT);
  pinMode(BYJ_IN2, OUTPUT);
  pinMode(BYJ_IN3, OUTPUT);
  pinMode(BYJ_IN4, OUTPUT);
  writeBYJ(0);

  pinMode(NEMA_LIMIT_FWD, INPUT_PULLUP);
  pinMode(NEMA_LIMIT_REV, INPUT_PULLUP);
  pinMode(BYJ_LIMIT_FWD, INPUT_PULLUP);
  pinMode(BYJ_LIMIT_REV, INPUT_PULLUP);

  Serial.println("=== SAN SANG DIEU KHIEN 6 KENH (RC + USB - NC LIMIT) ===");
  Serial.println("STAT|READY: ESP32 khoi dong thanh cong.");
}

void loop() {
  readUSB();
  readReceiver();

  updateNEMA();
  update28BYJ();
  updateServos();

  uint32_t nowMs = millis();

  // Gửi mẫu ghi chu trình mỗi 20ms khi đang bật chế độ Ghi
  if (isRecordingCycle && (nowMs - lastCycleSampleMs >= 20)) {
    lastCycleSampleMs = nowMs;
    Serial.printf("CYCLE|%lu|%ld|%ld|%d|%d|%d|%d\n",
                  nowMs - recordStartMs, nemaSteps, byjSteps,
                  servoCurrent[0], servoCurrent[1], servoCurrent[2], servoCurrent[3]);
    // Lưu ý: tách dấu '|' đúng chuẩn định dạng Python mong đợi
  }

  if (nowMs - lastPrintMs >= 250) {
    lastPrintMs = nowMs;
    Serial.printf("STAT|NEMA:%ld|BYJ:%ld|S:%d|%d|%d|%d\n",
                  nemaSteps, byjSteps,
                  servoCurrent[0], servoCurrent[1], servoCurrent[2], servoCurrent[3]);
  }
}