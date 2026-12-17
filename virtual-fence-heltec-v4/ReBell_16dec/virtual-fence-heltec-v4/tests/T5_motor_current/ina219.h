// =============================================================================
//  INA219 current sensor – DFRobot Gravity: I2C Digital Wattmeter (SEN0291)
//
//  Board: INA219 with a 10 mΩ shunt, ±8 A, VCC 3.3–5.5 V,
//         I2C address 0x40 / 0x41 / 0x44 / 0x45 (ADDR DIP switch).
//  The address is found automatically (all four are tried), so the DIP switch
//  position doesn't matter.
//
//  Collar wiring (second I2C bus "Wire1", the OLED keeps GPIO17/18):
//    Gravity SDA -> GPIO47 (J2 pin 13)
//    Gravity SCL -> GPIO33 (J2 pin 12)
//    Gravity VCC -> Ve     (J2 pin 3, 3.3 V, on while GPIO36 = LOW)
//    Gravity GND -> GND    (J2 pin 1)
//    Measurement terminal: in series in the motor's + supply
//      fuse -> terminal input (+), terminal output (-) -> DRI0044 VM, terminal GND -> common GND
//
//  Registers are read directly (no library needed).
//  Shunt register LSB = 10 µV; 10 µV / 10 mΩ = 1 mA per bit.
// =============================================================================
#pragma once
#include <Arduino.h>
#include <Wire.h>

#ifndef INA_SHUNT_MOHM
#define INA_SHUNT_MOHM   10          // Gravity SEN0291: 10 mΩ shunt
#endif

// Config: bus range 32 V, PGA /2 (±80 mV = ±8 A), 12-bit (532 µs), continuous shunt + bus
#define INA_CFG_RUN      0x299F
#define INA_CFG_OFF      0x2998      // same, mode 000 = power-down (~15 µA)
#define INA_REG_CONFIG   0x00
#define INA_REG_SHUNT    0x01
#define INA_REG_BUS      0x02

static TwoWire &inaWire = Wire1;
static uint8_t  inaAddr = 0;         // 0 = not found

static bool inaWrite(uint16_t reg, uint16_t val) {
  inaWire.beginTransmission(inaAddr);
  inaWire.write((uint8_t)reg);
  inaWire.write((uint8_t)(val >> 8));
  inaWire.write((uint8_t)(val & 0xFF));
  return inaWire.endTransmission() == 0;
}

static bool inaRead(uint8_t reg, int16_t &val) {
  inaWire.beginTransmission(inaAddr);
  inaWire.write(reg);
  if (inaWire.endTransmission(false) != 0) return false;
  if (inaWire.requestFrom((int)inaAddr, 2) != 2) return false;
  const uint8_t hi = inaWire.read(), lo = inaWire.read();
  val = (int16_t)((hi << 8) | lo);
  return true;
}

// Start the bus (once) and find the sensor. Call again after the sensor's power
// was off (Ve switched off): it re-writes the configuration. True if found.
static bool inaBegin(int sda, int scl) {
  static bool busStarted = false;
  if (!busStarted) {                          // 100 kHz + 10 ms timeout: as in the 11 Dec bench test
    inaWire.begin(sda, scl, 100000);
    inaWire.setTimeOut(10);
    busStarted = true;
  }
  static const uint8_t addrs[] = {0x40, 0x41, 0x44, 0x45};
  inaAddr = 0;
  for (uint8_t a : addrs) {
    inaWire.beginTransmission(a);
    if (inaWire.endTransmission() == 0) { inaAddr = a; break; }
  }
  if (!inaAddr) return false;
  if (!inaWrite(INA_REG_CONFIG, INA_CFG_RUN)) { inaAddr = 0; return false; }
  delay(2);                                   // first conversion
  return true;
}

static bool inaFound() { return inaAddr != 0; }

// Motor current in mA (positive = flowing from the terminal's + to - side).
// Returns INT32_MIN if the read failed.
static int32_t inaCurrentMa() {
  int16_t raw;
  if (!inaAddr || !inaRead(INA_REG_SHUNT, raw)) return INT32_MIN;
  return (int32_t)raw * 10 / INA_SHUNT_MOHM;  // raw * 10 µV / shunt
}

// Voltage on the terminal's - side (pack voltage after the fuse) in mV. 0 if failed.
static uint16_t inaBusMv() {
  int16_t raw;
  if (!inaAddr || !inaRead(INA_REG_BUS, raw)) return 0;
  return (uint16_t)(((uint16_t)raw >> 3) * 4);
}

static void inaSleep() { if (inaAddr) inaWrite(INA_REG_CONFIG, INA_CFG_OFF); }
static void inaWake()  { if (inaAddr) { inaWrite(INA_REG_CONFIG, INA_CFG_RUN); delay(2); } }
