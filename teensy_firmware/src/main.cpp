#include <Arduino.h>
#include "DriveController.h"
#include <IntervalTimer.h>
#include <NativeEthernet.h>
#include <NativeEthernetUdp.h>
#include <Metro.h>
#include <USBHost_t36.h>
#include <string.h>

// Set to 0 to disable the serial-driven potentiometer gain test harness.
#define ENABLE_POT_GAIN_TEST 1

// モーター速度制御器のゲインと制御周期 (1 ms)
const GainParams speedLoopGain = {8, 0.05,0.2};//kp=8,ki=0.05,kd=0.2
const double controlIntervalMs = 1.0;
const int controllerNodeId = 1;
const int canBusBaud = 1000000;

const uint8_t potentiometerPins[4] = {14, 15, 16, 17};
// ポテンショメータの全可動域を0～220度として扱う
const double potAngleRange = 220.0;
const double potCenterAngle = 110.0;
// 実機の機械的制限に合わせて設定する。0, 0の間はステップ試験を実行しない
const double potTestMechanicalMinAngle = 107.6;
const double potTestMechanicalMaxAngle = 126.7;
// 仮のポテンショメータPIDゲイン。調整時はRPM補正量の単位に注意する
const double potKp = 15.46; // RPM/degree
const double potKi = 0.0;  // RPM/(degree * second)
const double potKd = 0.0;  // RPM * second/degree
const double potAnalogMax = 4095.0;

// ---------- ネットワーク設定 ----------
byte mac[] = { 0x04, 0xE9, 0xE5, 0x00, 0x00, 0x01 };
IPAddress ip(192, 168, 1, 10);        // Teensy IP
IPAddress pc_ip(192, 168, 1, 20);     // ミニPC IP
unsigned int localPort = 8888;
EthernetUDP Udp;
USBHost usbHost;

// ---------- バイナリ構造体定義 ----------
#pragma pack(push, 1)
// 受信: PC -> Teensy (int16_t × 1個 = 2バイト)
struct CmdData {
  int16_t baseTargetRpm;
};

// 送信: Teensy -> PC (int16_t × 12個 = 24バイト)。詰め物なしで送受信する
struct SensorData {
  int16_t potAngles[4];   // ポテンショメータ角度 (0.01度単位、4個)
  int16_t motorRpms[4];   // 現在のモータ回転数 (4個)
  int16_t targetRpms[4];  // 各モータの目標回転数 (4個)
};
#pragma pack(pop)
// ----------------------------------------

int16_t targetMotorRpm = 0;
int16_t motorTargetRpms[4] = {};
Metro statusTimer(10);    // 0.01秒(100ms)周期
BusLink busBridge(controllerNodeId);
DriveController driveControl(busBridge, controlIntervalMs);
IntervalTimer updateTimer;
IntervalTimer serialUpdateTimer;
volatile bool serialOutputDue = false;
uint32_t lastPotUpdateUs = 0;

struct PotPidState {
  double integral = 0.0;
  double previousError = 0.0;
  bool hasPreviousError = false;
};

PotPidState potPidStates[4];
#if ENABLE_POT_GAIN_TEST
bool potTestMode = false;
double potTestAngle = potCenterAngle;
char serialCommandBuffer[32];
uint8_t serialCommandLength = 0;
bool serialCommandOverflow = false;
#endif

void markSerialOutputDue() {
  serialOutputDue = true;
}

#if ENABLE_POT_GAIN_TEST
void resetPotPidState(uint8_t id, double error) {
  PotPidState &state = potPidStates[id - 1];
  state.integral = 0.0;
  state.previousError = error;
  state.hasPreviousError = true;
}
#endif

double readPotAngle(uint8_t potPin);

// 目標角度から現在角度を引いた偏角をPIDでRPM補正量に変換する
int16_t calculateTargetRpm(double potAngle, int16_t baseRpm, uint8_t id,
                           double deltaTimeSeconds) {
  PotPidState &state = potPidStates[id - 1];
  const double error = potCenterAngle - potAngle;
  state.integral += error * deltaTimeSeconds;

  double derivative = 0.0;
  if (state.hasPreviousError && deltaTimeSeconds > 0.0) {
    derivative = (error - state.previousError) / deltaTimeSeconds;
  }
  state.previousError = error;
  state.hasPreviousError = true;

  const double rpmCorrection =
      potKp * error + potKi * state.integral + potKd * derivative;
  const double direction = baseRpm < 0 ? -1.0 : 1.0;
  const double targetRpm =
      static_cast<double>(baseRpm) + direction * rpmCorrection;
  const double boundedTargetRpm =
      constrain(targetRpm, static_cast<double>(INT16_MIN),
                static_cast<double>(INT16_MAX));
  return static_cast<int16_t>(round(boundedTargetRpm));
}

#if ENABLE_POT_GAIN_TEST
void processSerialCommand(const char *command) {
  if (strcmp(command, "TEST") == 0) {
    potTestMode = true;
    potTestAngle = potCenterAngle;
    resetPotPidState(4, 0.0);
  } else if (strcmp(command, "STEP1") == 0 ||
             strcmp(command, "STEP2") == 0) {
    if (!potTestMode) {
      return;
    }
    if (potTestMechanicalMinAngle < 0.0 ||
        potTestMechanicalMaxAngle > potAngleRange ||
        potTestMechanicalMinAngle >= potCenterAngle ||
        potTestMechanicalMaxAngle <= potCenterAngle ||
        potTestMechanicalMinAngle >= potTestMechanicalMaxAngle) {
      return;
    }

    potPidStates[3].integral = 0.0;
    potTestAngle = strcmp(command, "STEP1") == 0
                       ? potTestMechanicalMinAngle
                       : potTestMechanicalMaxAngle;
  } else if (strcmp(command, "CENTER") == 0) {
    if (!potTestMode) {
      return;
    }

    potTestAngle = potCenterAngle;
    resetPotPidState(4, 0.0);
  } else if (strcmp(command, "REAL") == 0) {
    potTestMode = false;
    const double actualAngle = readPotAngle(potentiometerPins[3]);
    resetPotPidState(4, potCenterAngle - actualAngle);
  }
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    const char character = static_cast<char>(Serial.read());
    if (character == '\r') continue;

    if (character == '\n') {
      if (!serialCommandOverflow) {
        serialCommandBuffer[serialCommandLength] = '\0';
        processSerialCommand(serialCommandBuffer);
      }
      serialCommandLength = 0;
      serialCommandOverflow = false;
    } else if (!serialCommandOverflow) {
      if (serialCommandLength < sizeof(serialCommandBuffer) - 1) {
        serialCommandBuffer[serialCommandLength++] = character;
      } else {
        serialCommandOverflow = true;
      }
    }
  }
}
#endif

double readPotAngle(uint8_t potPin) {
  // ADC値をポテンショメータの0～220度の可動域に換算する
  return (static_cast<double>(analogRead(potPin)) / potAnalogMax) *
         potAngleRange;
}

SensorData readSensorData() {
  SensorData data;
  for (uint8_t id = 1; id <= 4; ++id) {
    const double potentiometerAngle = readPotAngle(potentiometerPins[id - 1]);
    // 角度を0.01度単位の整数にして、RPMとともに送信用データへ格納する
    data.potAngles[id - 1] = static_cast<int16_t>(round(potentiometerAngle * 100.0));
    data.motorRpms[id - 1] = driveControl.getRpm(id);
    data.targetRpms[id - 1] = motorTargetRpms[id - 1];
  }
  return data;
}

void setup() {
  // シリアル、ADC、入力ピン、USB、Ethernet、UDP、CANバスを初期化する
  Serial.begin(115200);
  analogReadResolution(12);
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(potentiometerPins[i], INPUT);
  }
  usbHost.begin();
  Ethernet.begin(mac, ip);
  Udp.begin(localPort);
  busBridge.initBus(canBusBaud);

  // 4台のモーターを設定し、初期目標RPMを与えてトルクを有効化する
  for (uint8_t id = 1; id <= 4; ++id) {
    driveControl.configureMotorType(id, DRIVE_M3508);
    driveControl.setSpeedGain(id, speedLoopGain);
    driveControl.setTargetSpeed(id, targetMotorRpm);
    driveControl.enableTorque(id, true);
  }
  // 制御器の周期処理を1 ms間隔で実行する
  updateTimer.begin(DriveController::interruptHandler, controlIntervalMs * 1000);
  // シリアル出力要求を10 ms間隔で設定する（出力自体はloop内で行う）
  serialUpdateTimer.begin(markSerialOutputDue, 10000);
  
  delay(1000);
  Serial.println("==========================================");
  Serial.println("  Teensy UDP Binary Node Started");
  Serial.println("==========================================");
#if ENABLE_POT_GAIN_TEST
  Serial.println("# Commands: TEST, STEP1, STEP2, CENTER, REAL");
#endif
  Serial.println("time_ms,target_rpm,current_rpm");
}

void loop() {
#if ENABLE_POT_GAIN_TEST
  readSerialCommands();
#endif

  // PCから2バイトの基準RPMを受信する。サイズが違うパケットは処理しない
  int packetSize = Udp.parsePacket();
  if (packetSize == sizeof(CmdData)) {
    CmdData cmd;
    Udp.read((char*)&cmd, sizeof(CmdData));
    targetMotorRpm = cmd.baseTargetRpm;
    
    // Serial.print("[RX (受信)] PCからの回転指示: ");
    // Serial.println(targetMotorRpm);
  } else if (packetSize > 0) {
    Udp.flush();
  }
  // 約1 msごとに各ポテンショメータを読み、対応するモーターの目標RPMを更新する
  const uint32_t nowUs = micros();
  const uint32_t elapsedUs = nowUs - lastPotUpdateUs;
  if (elapsedUs >= 1000) {
    lastPotUpdateUs = nowUs;
    const double deltaTimeSeconds = elapsedUs / 1000000.0;
    for (uint8_t id = 1; id <= 4; ++id) {
      const double actualAngle = readPotAngle(potentiometerPins[id - 1]);
#if ENABLE_POT_GAIN_TEST
      const double controlAngle =
          id == 4 && potTestMode ? potTestAngle : actualAngle;
#else
      const double controlAngle = actualAngle;
#endif
      motorTargetRpms[id - 1] =
          targetMotorRpm == 0
              ? 0
              : calculateTargetRpm(controlAngle, targetMotorRpm, id,
                                   deltaTimeSeconds);
      driveControl.setTargetSpeed(id, motorTargetRpms[id - 1]);
    }
  }

  // 0.1秒ごとに4台分の角度とRPMをPCへバイナリ送信する
  if (statusTimer.check()) {
    const SensorData sendData = readSensorData();

    Udp.beginPacket(pc_ip, 8888);
    Udp.write((const uint8_t*)&sendData, sizeof(SensorData));
    Udp.endPacket();
  }

  // 10 msタイマー割り込みで立ったフラグをloop内で処理してシリアル出力する
  noInterrupts();
  const bool shouldPrintSerial = serialOutputDue;
  serialOutputDue = false;
  interrupts();
  if (shouldPrintSerial) {
    Serial.print(millis());
    Serial.print(",");
    Serial.print(motorTargetRpms[3]);
    Serial.print(",");
    Serial.println(driveControl.getRpm(4));
  }
}