#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <Adafruit_BNO08x.h>

const char* WIFI_SSID = "Ackermann_AMR";
const char* WIFI_PASS = "automatyka_pg";
WebSocketsServer webSocket = WebSocketsServer(81);

const int PIN_M1A = 4;
const int PIN_M1B = 5;
const int PIN_M2A = 7;
const int PIN_M2B = 6;
const int PIN_SERVO = 15;
const int PIN_BAT_ADC = 8;

const int ENC_L_A = 11;
const int ENC_L_B = 12;
const int ENC_R_A = 13;
const int ENC_R_B = 14;

const int PIN_I2C_SDA = 9;
const int PIN_I2C_SCL = 10;
const int PIN_LPN_L = 17;
const int PIN_LPN_R = 16;
const int PIN_INT_L = 1;
const int PIN_INT_R = 2;
const int PIN_INT_IMU = 21;

SparkFun_VL53L5CX sensorLeft;
SparkFun_VL53L5CX sensorRight;
VL53L5CX_ResultsData resultsLeft;
VL53L5CX_ResultsData resultsRight;

bool tofLReady = false;
bool tofRReady = false;
volatile int currentTofRes = 64;
volatile int pendingTofRes = 0;

Adafruit_BNO08x bno08x;
sh2_SensorValue_t sensorValue;
bool imuReady = false;
volatile unsigned long lastImuEventMs = 0;
volatile int imuHealthStatus = 0; // 1 = ok, 0 = brak raportów

volatile float g_yaw = 0.0f, g_pitch = 0.0f, g_roll = 0.0f;
volatile float g_accX = 0.0f, g_accY = 0.0f, g_accZ = 0.0f;

SemaphoreHandle_t tofMutex;
char readyBufTofL[420];
char readyBufTofR[420];
volatile bool hasNewTofL = false;
volatile bool hasNewTofR = false;

int motorSpeed = 190;
int currentLeftPWM = 0;
int currentRightPWM = 0;
int servoAngle = 90;

float filteredBatV = 0.0f;

unsigned long lastNonZeroDriveMs = 0;
bool pendingZeroStop = false;
const unsigned long MIN_DRIVE_PULSE_MS = 75;

unsigned long lastCmdRxMs = 0;
const unsigned long FAILSAFE_MS = 800;

portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
volatile long encLCount = 0;
volatile long encRCount = 0;
volatile uint32_t lastLUs = 0;
volatile uint32_t lastRUs = 0;

unsigned long lastTelMs = 0;

void IRAM_ATTR isrEncL() {
  uint32_t now = micros();
  if (now - lastLUs < 200) return;
  lastLUs = now;
  int bState = digitalRead(ENC_L_B);
  portENTER_CRITICAL_ISR(&encMux);
  if (bState == LOW) encLCount++;
  else encLCount--;
  portEXIT_CRITICAL_ISR(&encMux);
}

void IRAM_ATTR isrEncR() {
  uint32_t now = micros();
  if (now - lastRUs < 200) return;
  lastRUs = now;
  int bState = digitalRead(ENC_R_B);
  portENTER_CRITICAL_ISR(&encMux);
  if (bState == LOW) encRCount++;
  else encRCount--;
  portEXIT_CRITICAL_ISR(&encMux);
}

void setupPWM() {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcAttachChannel(PIN_M1A, 5000, 8, 0);
  ledcAttachChannel(PIN_M1B, 5000, 8, 1);
  ledcAttachChannel(PIN_M2A, 5000, 8, 2);
  ledcAttachChannel(PIN_M2B, 5000, 8, 3);
  ledcAttachChannel(PIN_SERVO, 50, 14, 4);
#else
  ledcSetup(0, 5000, 8); ledcAttachPin(PIN_M1A, 0);
  ledcSetup(1, 5000, 8); ledcAttachPin(PIN_M1B, 1);
  ledcSetup(2, 5000, 8); ledcAttachPin(PIN_M2A, 2);
  ledcSetup(3, 5000, 8); ledcAttachPin(PIN_M2B, 3);
  ledcSetup(4, 50, 14);  ledcAttachPin(PIN_SERVO, 4);
#endif
}

void setMotorChannel(int pin, int ch, int pwm) {
  pwm = constrain(pwm, 0, 255);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcWrite(pin, pwm);
#else
  ledcWrite(ch, pwm);
#endif
}

void writeMotorsImmediate(int l, int r) {
  currentLeftPWM = constrain(l, -255, 255);
  currentRightPWM = constrain(r, -255, 255);

  if (currentLeftPWM > 0) {
    setMotorChannel(PIN_M1A, 0, currentLeftPWM);
    setMotorChannel(PIN_M1B, 1, 0);
  } else if (currentLeftPWM < 0) {
    setMotorChannel(PIN_M1A, 0, 0);
    setMotorChannel(PIN_M1B, 1, -currentLeftPWM);
  } else {
    setMotorChannel(PIN_M1A, 0, 0);
    setMotorChannel(PIN_M1B, 1, 0);
  }

  if (currentRightPWM > 0) {
    setMotorChannel(PIN_M2A, 2, currentRightPWM);
    setMotorChannel(PIN_M2B, 3, 0);
  } else if (currentRightPWM < 0) {
    setMotorChannel(PIN_M2A, 2, 0);
    setMotorChannel(PIN_M2B, 3, -currentRightPWM);
  } else {
    setMotorChannel(PIN_M2A, 2, 0);
    setMotorChannel(PIN_M2B, 3, 0);
  }
}

void setMotors(int l, int r) {
  lastCmdRxMs = millis();
  if (l != 0 || r != 0) {
    lastNonZeroDriveMs = millis();
    pendingZeroStop = false;
    writeMotorsImmediate(l, r);
  } else {
    if (millis() - lastNonZeroDriveMs < MIN_DRIVE_PULSE_MS) {
      pendingZeroStop = true;
    } else {
      pendingZeroStop = false;
      writeMotorsImmediate(0, 0);
    }
  }
}

void setServo(int angle) {
  lastCmdRxMs = millis();
  servoAngle = constrain(angle, 45, 135);
  uint32_t duty = (map(servoAngle, 0, 180, 500, 2500) * 16384) / 20000;
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcWrite(PIN_SERVO, duty);
#else
  ledcWrite(4, duty);
#endif
}

void changeTofResInternal(int zones) {
  if (zones != 16 && zones != 64) return;
  currentTofRes = zones;
  int freq = (zones == 16) ? 15 : 10;

  if (tofLReady) {
    sensorLeft.stopRanging(); vTaskDelay(pdMS_TO_TICKS(40));
    sensorLeft.setResolution(zones); vTaskDelay(pdMS_TO_TICKS(40));
    sensorLeft.setRangingFrequency(freq); vTaskDelay(pdMS_TO_TICKS(40));
    sensorLeft.startRanging();
  }
  if (tofRReady) {
    sensorRight.stopRanging(); vTaskDelay(pdMS_TO_TICKS(40));
    sensorRight.setResolution(zones); vTaskDelay(pdMS_TO_TICKS(40));
    sensorRight.setRangingFrequency(freq); vTaskDelay(pdMS_TO_TICKS(40));
    sensorRight.startRanging();
  }
}

void setImuReports() {
  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 20000); // 50 Hz
  bno08x.enableReport(SH2_LINEAR_ACCELERATION, 20000);
}

void setupIMU() {
  if (bno08x.begin_I2C(0x4A, &Wire) || bno08x.begin_I2C(0x4B, &Wire)) {
    imuReady = true;
    setImuReports();
    lastImuEventMs = millis();
    imuHealthStatus = 1;
  }
}

void initSensors() {
  pinMode(PIN_LPN_L, OUTPUT);
  pinMode(PIN_LPN_R, OUTPUT);

  digitalWrite(PIN_LPN_R, LOW);
  digitalWrite(PIN_LPN_L, HIGH);
  delay(100);

  if (sensorLeft.begin() || sensorLeft.begin(0x2A)) {
    sensorLeft.setAddress(0x2A);
    sensorLeft.setResolution(currentTofRes);
    sensorLeft.setRangingFrequency(10);
    sensorLeft.startRanging();
    tofLReady = true;
  }

  digitalWrite(PIN_LPN_R, HIGH);
  delay(100);

  if (sensorRight.begin(0x29)) {
    sensorRight.setResolution(currentTofRes);
    sensorRight.setRangingFrequency(10);
    sensorRight.startRanging();
    tofRReady = true;
  }
}

void i2cSensorTask(void * parameter) {
  unsigned long lastTofPollMs = 0;
  unsigned long lastImuRecoveryTryMs = 0;
  char localBuf[420];

  for (;;) {
    if (pendingTofRes != 0) {
      int z = pendingTofRes;
      pendingTofRes = 0;
      changeTofResInternal(z);
    }

    if (imuReady) {
      if (bno08x.wasReset()) {
        setImuReports();
      }
      while (bno08x.getSensorEvent(&sensorValue)) {
        lastImuEventMs = millis();
        imuHealthStatus = 1;
        switch (sensorValue.sensorId) {
          case SH2_GAME_ROTATION_VECTOR: {
            float qr = sensorValue.un.gameRotationVector.real;
            float qi = sensorValue.un.gameRotationVector.i;
            float qj = sensorValue.un.gameRotationVector.j;
            float qk = sensorValue.un.gameRotationVector.k;
            float sqr = sq(qr); float sqi = sq(qi); float sqj = sq(qj); float sqk = sq(qk);
            float raw_roll  = atan2(2.0f * (qj * qk + qi * qr), (-sqi - sqj + sqk + sqr)) * 180.0f / PI;
            float raw_pitch = asin(-2.0f * (qi * qk - qj * qr)) * 180.0f / PI;
            float raw_yaw   = atan2(2.0f * (qi * qj + qk * qr), (sqi - sqj - sqk + sqr)) * 180.0f / PI;
            g_yaw   = -raw_yaw;
            g_pitch = -raw_roll;
            g_roll  = raw_pitch;
            break;
          }
          case SH2_LINEAR_ACCELERATION: {
            g_accX = sensorValue.un.linearAcceleration.x;
            g_accY = sensorValue.un.linearAcceleration.y;
            g_accZ = sensorValue.un.linearAcceleration.z;
            break;
          }
        }
      }

      // jeśli BNO085 milczy >600 ms, ponawiamy konfigurację raportów
      if (millis() - lastImuEventMs > 600) {
        imuHealthStatus = 0;
        if (millis() - lastImuRecoveryTryMs > 800) {
          lastImuRecoveryTryMs = millis();
          setImuReports();
        }
      }
    } else if (millis() - lastImuRecoveryTryMs > 2000) {
      lastImuRecoveryTryMs = millis();
      setupIMU();
    }

    if (millis() - lastTofPollMs >= 95) {
      lastTofPollMs = millis();
      int res = currentTofRes;

      if (tofLReady && sensorLeft.isDataReady() && sensorLeft.getRangingData(&resultsLeft)) {
        int pos = snprintf(localBuf, sizeof(localBuf), "TOF_L:");
        for (int i = 0; i < res && pos < 400; i++) {
          uint8_t st = resultsLeft.target_status[i];
          int rawD = resultsLeft.distance_mm[i];
          int d = ((st == 5 || st == 9) && rawD >= 55) ? rawD : 4000;
          pos += snprintf(localBuf + pos, sizeof(localBuf) - pos, (i < res - 1) ? "%d," : "%d", d);
        }
        if (xSemaphoreTake(tofMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
          strncpy(readyBufTofL, localBuf, sizeof(readyBufTofL));
          hasNewTofL = true;
          xSemaphoreGive(tofMutex);
        }
      }

      if (tofRReady && sensorRight.isDataReady() && sensorRight.getRangingData(&resultsRight)) {
        int pos = snprintf(localBuf, sizeof(localBuf), "TOF_R:");
        for (int i = 0; i < res && pos < 400; i++) {
          uint8_t st = resultsRight.target_status[i];
          int rawD = resultsRight.distance_mm[i];
          int d = ((st == 5 || st == 9) && rawD >= 55) ? rawD : 4000;
          pos += snprintf(localBuf + pos, sizeof(localBuf) - pos, (i < res - 1) ? "%d," : "%d", d);
        }
        if (xSemaphoreTake(tofMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
          strncpy(readyBufTofR, localBuf, sizeof(readyBufTofR));
          hasNewTofR = true;
          xSemaphoreGive(tofMutex);
        }
      }
    }

    vTaskDelay(pdMS_TO_TICKS(4));
  }
}

void processCommand(String s) {
  s.trim();
  if (s.length() == 0) return;

  if (s.startsWith("M:")) {
    int c1 = s.indexOf(',');
    int c2 = s.indexOf(',', c1 + 1);
    if (c1 >= 2 && c2 > c1) {
      int lPwm = s.substring(2, c1).toInt();
      int rPwm = s.substring(c1 + 1, c2).toInt();
      int srv  = s.substring(c2 + 1).toInt();
      setServo(srv);
      setMotors(lPwm, rPwm);
    }
    return;
  }

  if (s.startsWith("PING:")) {
    String pong = "PONG:" + s.substring(5);
    webSocket.broadcastTXT(pong);
    Serial.println(pong);
    return;
  }
  if (s.startsWith("P:")) { motorSpeed = constrain(s.substring(2).toInt(), 0, 255); return; }
  if (s.startsWith("V:")) { setServo(s.substring(2).toInt()); return; }
  if (s.startsWith("RES:")) {
    String val = s.substring(4); val.trim();
    pendingTofRes = (val == "64" || val == "8x8" || val == "8") ? 64 : 16;
    return;
  }

  switch (toupper(s[0])) {
    case 'W': setMotors(motorSpeed, motorSpeed); break;
    case 'S': setMotors(-motorSpeed, -motorSpeed); break;
    case 'X': pendingZeroStop = false; writeMotorsImmediate(0, 0); break;
    case '1': setMotors(motorSpeed, 0); break;
    case '2': setMotors(0, motorSpeed); break;
    case 'A': setServo(60); setMotors(motorSpeed, (int)(motorSpeed * 0.65)); break;
    case 'D': setServo(120); setMotors((int)(motorSpeed * 0.65), motorSpeed); break;
    case 'Q': setServo(servoAngle - 10); break;
    case 'E': setServo(servoAngle + 10); break;
    case 'C': setServo(90); break;
    case 'R':
      portENTER_CRITICAL(&encMux);
      encLCount = 0;
      encRCount = 0;
      portEXIT_CRITICAL(&encMux);
      break;
  }
}

void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
  if (type == WStype_TEXT) {
    String msg = "";
    msg.reserve(length + 2);
    for (size_t i = 0; i < length; i++) msg += (char)payload[i];
    processCommand(msg);
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);

  tofMutex = xSemaphoreCreateMutex();

  setupPWM();
  writeMotorsImmediate(0, 0);
  setServo(90);

  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrEncR, RISING);

  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  delay(100);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);

  webSocket.begin();
  webSocket.onEvent(onWebSocketEvent);

  Wire.setBufferSize(1024);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(200000); // wyżej BNO085 zawieszał się z 2x VL53L5CX

  setupIMU();
  delay(50);
  initSensors();

  xTaskCreatePinnedToCore(i2cSensorTask, "I2C_Sensors", 8192, NULL, 1, NULL, 0);
}

void loop() {
  webSocket.loop();

  if (Serial.available()) {
    processCommand(Serial.readStringUntil('\n'));
  }

  if (pendingZeroStop && (millis() - lastNonZeroDriveMs >= MIN_DRIVE_PULSE_MS)) {
    pendingZeroStop = false;
    writeMotorsImmediate(0, 0);
  }

  if ((currentLeftPWM != 0 || currentRightPWM != 0) && (millis() - lastCmdRxMs > FAILSAFE_MS)) {
    pendingZeroStop = false;
    writeMotorsImmediate(0, 0);
    setServo(90);
  }

  if (millis() - lastTelMs >= 90) {
    unsigned long nowMs = millis();
    lastTelMs = nowMs;

    long safeEncL, safeEncR;
    portENTER_CRITICAL(&encMux);
    safeEncL = encLCount;
    safeEncR = encRCount;
    portEXIT_CRITICAL(&encMux);

    // uśrednianie 16 próbek ADC (dzielnik 100k / 47k)
    uint32_t sumMv = 0;
    for (int i = 0; i < 16; i++) {
      sumMv += analogReadMilliVolts(PIN_BAT_ADC);
    }
    const float BAT_DIVIDER_CALIB = 147.0f / 47.0f;
    float rawBatV = ((sumMv / 16.0f) / 1000.0f) * BAT_DIVIDER_CALIB;
    if (filteredBatV < 1.0f) filteredBatV = rawBatV;
    else filteredBatV = 0.92f * filteredBatV + 0.08f * rawBatV;

    // pole 14 (imuHealthStatus) przekazuje stan BNO085 do aplikacji
    char telBuf[190];
    snprintf(telBuf, sizeof(telBuf),
             "T:%ld,%ld,%.2f,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%lu,%d",
             safeEncL, safeEncR, filteredBatV, currentLeftPWM, currentRightPWM, servoAngle,
             g_yaw, g_pitch, g_roll, g_accX, g_accY, g_accZ, nowMs, imuHealthStatus);
    webSocket.broadcastTXT(telBuf);
    Serial.println(telBuf);
  }

  if (hasNewTofL || hasNewTofR) {
    char sendL[420] = {0};
    char sendR[420] = {0};
    if (xSemaphoreTake(tofMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      if (hasNewTofL) { strncpy(sendL, readyBufTofL, sizeof(sendL)); hasNewTofL = false; }
      if (hasNewTofR) { strncpy(sendR, readyBufTofR, sizeof(sendR)); hasNewTofR = false; }
      xSemaphoreGive(tofMutex);
    }
    if (sendL[0] != '\0') { webSocket.broadcastTXT(sendL); Serial.println(sendL); }
    if (sendR[0] != '\0') { webSocket.broadcastTXT(sendR); Serial.println(sendR); }
  }
}
