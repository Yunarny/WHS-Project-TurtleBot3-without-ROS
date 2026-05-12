#include <Dynamixel2Arduino.h>

// ---- Hardware definitions ----
#if defined(ARDUINO_OpenCR)
  #define DXL_SERIAL   Serial3
  #define DEBUG_SERIAL Serial
  const int DXL_DIR_PIN = 84;
#else
  #define DXL_SERIAL   Serial1
  #define DEBUG_SERIAL Serial
  const int DXL_DIR_PIN = 2;
#endif

// ---- Dynamixel setup ----
#define DXL_LEFT_ID   1
#define DXL_RIGHT_ID  2
#define DXL_BAUD      1000000
#define DXL_PROTOCOL  2.0

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

// ---- Globals ----
int leftSpeed = 0;
int rightSpeed = 0;
unsigned long lastCmdTime = 0;
const unsigned long TIMEOUT = 2000; // Stop motors if no command for 2s

void setup() {
  DEBUG_SERIAL.begin(115200);
  Serial.begin(115200);   // USB link to Raspberry Pi

  dxl.begin(DXL_BAUD);
  dxl.setPortProtocolVersion(DXL_PROTOCOL);

  int ids[2] = {DXL_LEFT_ID, DXL_RIGHT_ID};
  for (int i = 0; i < 2; i++) {
    int id = ids[i];
    if (dxl.ping(id)) {
      DEBUG_SERIAL.print("✅ Found DXL ID: "); DEBUG_SERIAL.println(id);

      dxl.torqueOff(id);
      dxl.setOperatingMode(id, OP_VELOCITY);
      delay(20);  // give EEPROM time
      dxl.writeControlTableItem(PROFILE_ACCELERATION, id, 50);
      dxl.writeControlTableItem(PROFILE_VELOCITY, id, 0);
      dxl.torqueOn(id);
      dxl.ledOn(id);
      delay(50);
    } else {
      DEBUG_SERIAL.print("⚠️ No response from ID "); DEBUG_SERIAL.println(id);
    }
  }

  DEBUG_SERIAL.println("🔹 OpenCR ready for Pi control");
  Serial.println("READY");
}

// ---- Set motor speeds immediately ----
void applyMotorSpeeds() {
  dxl.setGoalVelocity(DXL_LEFT_ID, leftSpeed);
  dxl.setGoalVelocity(DXL_RIGHT_ID, rightSpeed);
}

// ---- Main loop ----
void loop() {
  // ---- Read commands from Raspberry Pi (non-blocking) ----
  while (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    lastCmdTime = millis();

    if (cmd.startsWith("L")) {
      int rIndex = cmd.indexOf('R');
      if (rIndex > 0) {
        leftSpeed = cmd.substring(1, rIndex).toInt();
        rightSpeed = cmd.substring(rIndex + 1).toInt();
        applyMotorSpeeds();
        DEBUG_SERIAL.print("Command: L"); DEBUG_SERIAL.print(leftSpeed);
        DEBUG_SERIAL.print(" R"); DEBUG_SERIAL.println(rightSpeed);
      }
    } else if (cmd.equals("STOP")) {
      leftSpeed = 0;
      rightSpeed = 0;
      applyMotorSpeeds();
    }
  }

  // ---- Safety timeout ----
  if (millis() - lastCmdTime > TIMEOUT) {
    leftSpeed = 0;
    rightSpeed = 0;
    applyMotorSpeeds();
    lastCmdTime = millis();
  }
}
