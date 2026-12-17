/*
  T5 – Motor + INA219 current test (collar wiring)
  --------------------------------------------------
  Hardware: Heltec V4, DRI0044 motor driver, GW4632 worm-gear motor,
            DFRobot Gravity INA219 (SEN0291, "I2C Digital Wattmeter").

  Wiring (same as the collar):
    DRI0044 DIR1 <- GPIO6  (J3 pin 17)     DRI0044 PWM1 <- GPIO48 (J2 pin 14)
    DRI0044 GND  -> J3 pin 1               DRI0044 VM   <- INA219 terminal output (-)
    Gravity SDA  -> GPIO47 (J2 pin 13)     Gravity SCL  -> GPIO33 (J2 pin 12)
    Gravity VCC  -> Ve (J2 pin 3, 3.3 V)   Gravity GND  -> J2 pin 1
    Pack + -> 2 A fuse -> INA219 terminal input (+);  terminal GND -> common GND

  What it does:
    - Screen + Serial show the motor current and the pack voltage, every second.
    - PRG button: one move, alternately RELEASE (DIR HIGH) and CLAMP (DIR LOW).
      Serial: type r = release, c = clamp, s = stop-current scan off/on.
    - During a move the current is printed every 20 ms, so you can see how it
      rises when the wire reaches the end. The motor stops when the current
      stays above STOP_MA for STOP_SAMPLES readings (after the first INRUSH_MS),
      or at the latest after RELEASE_MS / CLAMP_MS.
    - At the end of each move: run time, why it stopped, peak current.

  Use it to find the right STOP_MA: note the current while the motor runs freely
  and when it reaches the end. Put STOP_MA in between, then copy it to
  MOTOR_STOP_MA in vf_collar/config.h.

  START WITH THE WIRE HALF-WAY, so neither direction hits the end in the first run.
  Serial Monitor 115200.
*/
#include <Wire.h>
#include <SSD1306Wire.h>
#include "heltec_v4.h"
#include "ina219.h"

// ------------------------------------------------------------- settings -----
#define RELEASE_MS     2000     // longest release move (DIR HIGH)
#define CLAMP_MS       4000     // longest clamp move   (DIR LOW)
#define RAMP_MS        100      // soft start
#define DUTY_PCT       100      // 100 = full pack voltage
#define PWM_HZ         20000
#define STOP_MA        1200     // stop above this current ...
#define STOP_SAMPLES   1        // ... for this many readings in a row (bench test 11 Dec: 1)
#define INRUSH_MS      500      // ignore the start-up current (bench test 11 Dec: 500 ms)
#define DIR_RELEASE    HIGH
#define DIR_CLAMP      LOW

SSD1306Wire display(OLED_ADDR, PIN_OLED_SDA, PIN_OLED_SCL);
bool currentStop = true;

void show(const String &l1, const String &l2, const String &l3) {
  display.clear();
  display.setFont(ArialMT_Plain_16);
  display.drawString(0, 0, l1);
  display.setFont(ArialMT_Plain_10);
  display.drawString(0, 26, l2);
  display.drawString(0, 42, l3);
  display.display();
}

void motorOff() {
  ledcWrite(PIN_MOTOR_PWM, 0);
  ledcDetach(PIN_MOTOR_PWM);
  pinMode(PIN_MOTOR_PWM, OUTPUT);
  digitalWrite(PIN_MOTOR_PWM, LOW);
  digitalWrite(PIN_MOTOR_DIR, LOW);
}

void move(bool release) {
  const uint32_t maxMs = release ? RELEASE_MS : CLAMP_MS;
  const uint32_t full = 255UL * DUTY_PCT / 100;
  Serial.printf("\n--- %s (max %lu ms, stop %s %d mA) ---\n", release ? "RELEASE" : "CLAMP",
                (unsigned long)maxMs, currentStop ? "above" : "OFF, would be", STOP_MA);
  Serial.println("   ms     mA");
  show(release ? "RELEASE" : "CLAMP", "motor running...", "");
  digitalWrite(PIN_MOTOR_DIR, release ? DIR_RELEASE : DIR_CLAMP);
  ledcAttach(PIN_MOTOR_PWM, PWM_HZ, 8);

  const char *why = "time";
  int32_t peak = 0, lastPrint = -20;
  uint8_t over = 0;
  const uint32_t t0 = millis();
  while (millis() - t0 < maxMs) {
    const uint32_t t = millis() - t0;
    ledcWrite(PIN_MOTOR_PWM, t < RAMP_MS ? full * (t + 1) / RAMP_MS : full);
    const int32_t ma = inaCurrentMa();
    if (ma != INT32_MIN) {
      const int32_t a = ma < 0 ? -ma : ma;
      if (a > peak) peak = a;
      if ((int32_t)t - lastPrint >= 20) { Serial.printf("%5lu  %5ld\n", (unsigned long)t, (long)ma); lastPrint = t; }
      if (t >= INRUSH_MS && a > STOP_MA) {
        if (++over >= STOP_SAMPLES && currentStop) { why = "current"; break; }
      } else {
        over = 0;
      }
    }
    if (digitalRead(PIN_BUTTON) == LOW && t > 300) { why = "button"; break; }   // emergency stop
    delay(2);
  }
  motorOff();
  const uint32_t ran = millis() - t0;
  Serial.printf("--- stopped after %lu ms (%s), peak %ld mA ---\n", (unsigned long)ran, why, (long)peak);
  show("Motor OFF", String(why) + " after " + String(ran / 1000.0f, 1) + " s",
       "peak " + String(peak / 1000.0f, 2) + " A");
  delay(1500);
  while (digitalRead(PIN_BUTTON) == LOW) delay(10);
}

void setup() {
  pinMode(PIN_MOTOR_PWM, OUTPUT); digitalWrite(PIN_MOTOR_PWM, LOW);   // motor off first
  pinMode(PIN_MOTOR_DIR, OUTPUT); digitalWrite(PIN_MOTOR_DIR, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  Serial.begin(115200);
  delay(1500);
  vextOn();                                       // OLED + Ve (INA219 power)
  pinMode(PIN_OLED_RST, OUTPUT);
  digitalWrite(PIN_OLED_RST, LOW); delay(20); digitalWrite(PIN_OLED_RST, HIGH); delay(20);
  display.init();
  display.flipScreenVertically();

  Serial.println("\n=== T5 motor + INA219 test ===  PRG = move, or type r / c / s");
  if (inaBegin(PIN_INA_SDA, PIN_INA_SCL)) {
    Serial.printf("INA219 found at 0x%02X\n", inaAddr);
  } else {
    Serial.println("INA219 NOT FOUND: check SDA=GPIO47 (J2-13), SCL=GPIO33 (J2-12), VCC=Ve (J2-3), GND");
    show("NO INA219", "SDA 47 (J2-13)  SCL 33 (J2-12)", "VCC Ve (J2-3), GND");
  }
}

void loop() {
  static bool nextRelease = true;
  static uint32_t lastShow = 0;

  if (!inaFound()) {                               // keep looking (wiring fixed while running)
    delay(1000);
    if (inaBegin(PIN_INA_SDA, PIN_INA_SCL)) Serial.printf("INA219 found at 0x%02X\n", inaAddr);
    return;
  }
  if (digitalRead(PIN_BUTTON) == LOW) {
    delay(30);
    while (digitalRead(PIN_BUTTON) == LOW) delay(10);
    move(nextRelease);
    nextRelease = !nextRelease;
  }
  if (Serial.available()) {
    const char c = Serial.read();
    if (c == 'r') move(true);
    if (c == 'c') move(false);
    if (c == 's') { currentStop = !currentStop; Serial.printf("current stop %s\n", currentStop ? "ON" : "OFF (timer only)"); }
  }
  if (millis() - lastShow > 1000) {
    lastShow = millis();
    const int32_t ma = inaCurrentMa();
    const uint16_t mv = inaBusMv();
    Serial.printf("idle: %ld mA, pack %.2f V\n", (long)ma, mv / 1000.0f);
    show(String(ma) + " mA", "pack " + String(mv / 1000.0f, 2) + " V",
         String("next: ") + (nextRelease ? "RELEASE" : "CLAMP") + " (PRG)");
  }
}
