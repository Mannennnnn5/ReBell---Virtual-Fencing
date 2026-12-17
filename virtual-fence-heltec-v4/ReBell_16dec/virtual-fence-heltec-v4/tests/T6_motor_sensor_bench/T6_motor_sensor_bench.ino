/*
  T6 - motor + Gravity INA219 bench test (the sketch used for the 11 Dec test, unchanged)
  Libraries: Adafruit GFX + Adafruit SSD1306. PRG = run the motor, CW and CCW alternately;
  it stops at >= 1.2 A after a 500 ms start-up window. NO time limit: keep a hand on the
  switch, the release direction has no hard stop.
  Pins: INA219 SDA 47 / SCL 33, DIR 6, PWM 48, PRG 0, OLED 17/18/21, Vext 36.
*/

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

// ===============================
// PIN DEFINITIONS
// ===============================

#define INA_SDA 47
#define INA_SCL 33

#define DIR_PIN 6
#define PWM_PIN 48
#define PRG_PIN 0

#define OLED_SDA 17
#define OLED_SCL 18
#define OLED_RST 21
#define VEXT_PIN 36

Adafruit_SSD1306 display(
  128, 64, &Wire, OLED_RST
);

// ===============================
// PARAMETERS
// ===============================

const float SHUNT_RESISTANCE = 0.01;
const float CURRENT_LIMIT = 1.2;

const unsigned long STARTUP_TIME = 500;
const unsigned long REVERSE_DELAY = 300;
const unsigned long SENSOR_INTERVAL = 5;
const unsigned long DISPLAY_INTERVAL = 150;
const unsigned long DEBOUNCE_TIME = 30;

// ===============================
// VARIABLES
// ===============================

uint8_t inaAddress = 0;

float voltage = 0;
float current = 0;
float power = 0;

float startupPeak = 0;
float runningPeak = 0;

bool sensorOK = false;
bool motorRunning = false;
bool pendingStart = false;

bool nextClockwise = true;
bool clockwise = true;

bool lastButtonReading = HIGH;
bool stableButtonState = HIGH;

unsigned long motorStartTime = 0;
unsigned long motorStopTime = 0;
unsigned long lastDebounceTime = 0;
unsigned long lastSensorTime = 0;
unsigned long lastDisplayTime = 0;

const char* motorStatus = "READY";

// ===============================
// INA219 REGISTER READING
// ===============================

bool readRegister(uint8_t reg, uint16_t &value) {

  Wire1.beginTransmission(inaAddress);
  Wire1.write(reg);

  if (Wire1.endTransmission(false) != 0)
    return false;

  if (Wire1.requestFrom(
      inaAddress, (uint8_t)2) != 2)
    return false;

  value = ((uint16_t)Wire1.read() << 8)
          | Wire1.read();

  return true;
}

// ===============================
// INA219 INITIALIZATION
// ===============================

bool initINA219() {

  inaAddress = 0;

  for (uint8_t addr = 0x40;
       addr <= 0x4F; addr++) {

    Wire1.beginTransmission(addr);

    if (Wire1.endTransmission() == 0) {
      inaAddress = addr;
      break;
    }
  }

  if (inaAddress == 0)
    return false;

  Wire1.beginTransmission(inaAddress);
  Wire1.write(0x00);
  Wire1.write(0x01);
  Wire1.write(0x9F);

  if (Wire1.endTransmission() != 0) {
    inaAddress = 0;
    return false;
  }

  return true;
}

// ===============================
// SENSOR MEASUREMENTS
// ===============================

bool readSensor() {

  if (inaAddress == 0)
    return false;

  uint16_t rawShunt, rawBus;

  if (!readRegister(0x01, rawShunt) ||
      !readRegister(0x02, rawBus)) {
    return false;
  }

  float shuntVoltage =
    (int16_t)rawShunt * 0.00001;

  current = shuntVoltage / SHUNT_RESISTANCE;
  voltage = (rawBus >> 3) * 0.004;
  power = voltage * current;

  return true;
}

// ===============================
// STOP MOTOR
// ===============================

void stopMotor(const char* reason) {

  digitalWrite(PWM_PIN, LOW);

  motorRunning = false;
  pendingStart = false;

  motorStopTime = millis();
  motorStatus = reason;
}

// ===============================
// START MOTOR
// ===============================

void startMotor() {

  if (!sensorOK ||
      fabsf(current) >= CURRENT_LIMIT) {

    stopMotor("START BLOCKED");
    return;
  }

  digitalWrite(PWM_PIN, LOW);

  digitalWrite(
    DIR_PIN,
    clockwise ? HIGH : LOW
  );

  startupPeak = 0;
  runningPeak = 0;

  // Reset startup timer at every start
  motorStartTime = millis();

  digitalWrite(PWM_PIN, HIGH);

  motorRunning = true;
  pendingStart = false;

  motorStatus = "STARTING";
}

// ===============================
// BUTTON ACTION
// ===============================

void onButtonPress() {

  if (!sensorOK) {
    stopMotor("SENSOR ERROR");
    return;
  }

  // Stop before reversing direction
  if (motorRunning || pendingStart) {
    stopMotor("REVERSING");
  }

  // CW -> CCW -> CW -> CCW
  clockwise = nextClockwise;
  nextClockwise = !nextClockwise;

  pendingStart = true;
  motorStatus = "WAITING";
}

// ===============================
// BUTTON DEBOUNCE
// ===============================

void checkButton() {

  bool reading = digitalRead(PRG_PIN);

  if (reading != lastButtonReading) {
    lastDebounceTime = millis();
  }

  if (millis() - lastDebounceTime
      >= DEBOUNCE_TIME) {

    if (reading != stableButtonState) {

      stableButtonState = reading;

      if (stableButtonState == LOW) {
        onButtonPress();
      }
    }
  }

  lastButtonReading = reading;
}

// ===============================
// OLED DISPLAY
// ===============================

void updateDisplay() {

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  display.print("ReBell | ");
  display.print(clockwise ? "CW" : "CCW");

  display.drawLine(
    0, 9, 127, 9, SSD1306_WHITE
  );

  if (!sensorOK) {

    display.setCursor(0, 16);
    display.println("INA219 ERROR");
    display.println("Motor disabled");
    display.display();
    return;
  }

  display.setCursor(0, 12);
  display.print("Voltage: ");
  display.print(voltage, 2);
  display.print(" V");

  display.setCursor(0, 21);
  display.print("Current: ");
  display.print(current, 3);
  display.print(" A");

  display.setCursor(0, 30);
  display.print("Power:   ");
  display.print(power, 2);
  display.print(" W");

  display.setCursor(0, 39);
  display.print("StartPk: ");
  display.print(startupPeak, 3);
  display.print(" A");

  display.setCursor(0, 48);
  display.print("RunPeak: ");
  display.print(runningPeak, 3);
  display.print(" A");

  display.setCursor(0, 57);
  display.print(motorStatus);

  display.display();
}

// ===============================
// SETUP
// ===============================

void setup() {

  pinMode(PWM_PIN, OUTPUT);
  digitalWrite(PWM_PIN, LOW);

  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(DIR_PIN, LOW);

  pinMode(PRG_PIN, INPUT_PULLUP);

  lastButtonReading = digitalRead(PRG_PIN);
  stableButtonState = lastButtonReading;

  pinMode(VEXT_PIN, OUTPUT);
  digitalWrite(VEXT_PIN, LOW);

  delay(100);

  Wire.begin(OLED_SDA, OLED_SCL, 400000);

  Wire1.begin(INA_SDA, INA_SCL, 100000);
  Wire1.setTimeOut(10);

  display.begin(
    SSD1306_SWITCHCAPVCC,
    0x3C,
    true,
    false
  );

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(28, 15);
  display.print("ReBell");

  display.setTextSize(1);
  display.setCursor(10, 42);
  display.print("Motor Sensor Test");

  display.display();

  delay(1000);

  sensorOK = initINA219();

  if (sensorOK) {
    sensorOK = readSensor();
  }

  motorStatus = sensorOK
                ? "READY"
                : "SENSOR ERROR";

  updateDisplay();
}

// ===============================
// MAIN LOOP
// ===============================

void loop() {

  unsigned long now = millis();

  // 1. Read current sensor

  if (now - lastSensorTime >= SENSOR_INTERVAL) {

    lastSensorTime = now;

    sensorOK = readSensor();

    // Communication protection always active
    if (!sensorOK) {

      stopMotor("SENSOR ERROR");

    } else if (motorRunning) {

      float currentMagnitude = fabsf(current);

      unsigned long elapsed =
        millis() - motorStartTime;

      // FIRST 500 ms:
      // Measure current but ignore 1.2 A cutoff

      if (elapsed < STARTUP_TIME) {

        motorStatus = "STARTING";

        if (currentMagnitude > startupPeak) {
          startupPeak = currentMagnitude;
        }

      } else {

        // AFTER 500 ms:
        // Activate current protection

        motorStatus = "RUNNING";

        if (currentMagnitude > runningPeak) {
          runningPeak = currentMagnitude;
        }

        if (currentMagnitude >= CURRENT_LIMIT) {
          stopMotor("OVERCURRENT");
        }
      }
    }
  }

  // 2. PRG button

  checkButton();

  // 3. Start after reversal delay

  if (pendingStart && !motorRunning) {

    if (millis() - motorStopTime
        >= REVERSE_DELAY) {

      sensorOK = readSensor();
      startMotor();
    }
  }

  // 4. Update OLED

  if (millis() - lastDisplayTime
      >= DISPLAY_INTERVAL) {

    lastDisplayTime = millis();
    updateDisplay();
  }
}
