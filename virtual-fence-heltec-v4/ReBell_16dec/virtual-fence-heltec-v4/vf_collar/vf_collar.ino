// =============================================================================
//  Alpine Virtual Fence – COLLAR firmware (Heltec WiFi LoRa 32 V4)
//
//  One cycle:
//    1. get a GPS fix from the L76K (NMEA, TinyGPSPlus)
//    2. signed distance to the fence polygon stored on the collar
//    3. bell: worm-gear motor releases (RING, MOTOR_RELEASE_MS) or clamps
//       (silent, MOTOR_SILENCE_MS) the bell wire (motorMove), events (exit/return)
//    4. report position in this collar's TDMA slot, listen for the gateway's
//       reply (ACK, CONFIG, FENCE chunks)
//    5. far inside the fence -> sleep until the next slot (GPS + report every 4 s in the test)
//       near the fence / outside -> stay awake: GPS every 1 s, report every 2 s
//
//  Arduino IDE: board "Heltec WiFi LoRa 32(V3)" or "ESP32S3 Dev Module"
//  (see README). Libraries: RadioLib, TinyGPSPlus, ThingPulse SSD1306.
// =============================================================================
#include "config.h"                // first: holds the VF_BENCH switch
#include <Wire.h>
#include <Preferences.h>
#include <TinyGPSPlus.h>
#if !VF_BENCH
#include <SSD1306Wire.h>
#endif
#include "esp_sleep.h"
#include "driver/gpio.h"

#include "heltec_v4.h"
#include "protocol.h"
#include "geofence.h"
#include "vf_radio.h"
#define USE_INA (MOTOR_CURRENT_STOP && !VF_BENCH)
#if USE_INA
#include "ina219.h"
#endif

#if VF_DEBUG
#define LOG(...) Serial.printf(__VA_ARGS__)
#else
#define LOG(...) do {} while (0)
#endif

// ------------------------------------------------------------- devices ------
HardwareSerial GPSSerial(1);
TinyGPSPlus    gps;
Preferences    prefs;
SSD1306Wire    display(OLED_ADDR, PIN_OLED_SDA, PIN_OLED_SCL);
uint16_t       DEVICE_ID = 1;

// --------------------------------------------- state kept across deep sleep -
struct CollarConfig {
  uint8_t  ver;
  uint16_t reportPeriodS;
  uint8_t  nearDistM, bellEnabled, cueMaxS, cuePauseS, maxEpisodes, escapeDistM;
};

struct PendingEvent { uint8_t event, seq, tries; };

#define STATE_MAGIC 0xC0FFEE06
struct RtcState {
  uint32_t magic;
  uint8_t  seq;
  uint8_t  zone;               // VfZone
  uint8_t  outsideCount;       // consecutive outside fixes (debounce)
  uint8_t  episodes;           // bell cue episodes in this excursion
  bool     lowBattSent;
  bool     haveTime;
  bool     servoRing;          // last commanded servo position
  uint64_t epochMsAtSleep;
  uint64_t sleepMs;
  uint64_t nextSlotMs;         // UTC ms of next TDMA slot
  int32_t  lat, lon;           // last good fix
  int16_t  distM;
  uint8_t  sats, hAccDm;
  bool     fixValid;
  uint32_t airtimeMsThisHour;
  uint32_t airtimeHour;
  PendingEvent events[4];
  uint8_t  nEvents;
  uint32_t txCount, rxCount;
  uint8_t  mode;               // VfBellMode chosen by the farmer
  bool failsafeActive, linkSeen, motorKnown, calibrationFault;
  uint64_t elapsedAtWake, lastGatewayRx;
};

RTC_DATA_ATTR RtcState     st;
RTC_DATA_ATTR CollarConfig cfg;
RTC_DATA_ATTR Geofence     fence;
RTC_DATA_ATTR Geofence     staging;          // fence being received in chunks
RTC_DATA_ATTR uint32_t     stagingMask;
RTC_DATA_ATTR char         cowName[VF_NAME_MAX + 1];   // name from the website, empty = built-in name
RTC_DATA_ATTR uint8_t      cowNameVer;                 // its version, reported to the gateway

// ------------------------------------------------------- runtime (RAM) ------
static uint64_t epochMsRef = 0;
static uint32_t millisRef = 0;
static bool     bellOn = false;
static uint16_t battMvCache = 0;                // battery, measured every BATT_CHECK_MS
static uint32_t battReadMs = 0;
static uint32_t soundUntilMs = 0;               // "ring now" from the website, 0 = off
static uint64_t elapsedMs() {
  // Extend millis across wraparound within an awake session as well as deep sleep.
  static uint32_t prev = 0;
  static uint64_t wraps = 0;
  const uint32_t now = millis();
  if (now < prev) wraps += 0x100000000ULL;
  prev = now;
  return st.elapsedAtWake + wraps + now;
}
static bool linkFresh() { return st.linkSeen && elapsedMs() - st.lastGatewayRx < LORA_FAILSAFE_MS; }
static uint32_t nextUnslottedMs = 0;
static bool motorBusy = false;
static volatile bool radioIrq = false;
static void IRAM_ATTR onRadioIrq() { radioIrq = true; }

// =============================================================================
//  Time, waiting, persistence
// =============================================================================
static uint64_t nowEpochMs() { return st.haveTime ? epochMsRef + (uint32_t)(millis() - millisRef) : 0; }
static void setEpoch(uint64_t ms) { epochMsRef = ms; millisRef = millis(); st.haveTime = true; }

// Satellites HEARD (with a signal), from the $xxGSV sentences - shown on the screen while
// searching (gps.satellites = satellites USED for a fix, which stays 0 until the fix).
static uint8_t gsvHeard[4], gsvBest[4];          // per system: GPS, BeiDou, GLONASS, Galileo
static uint8_t gsvTmpHeard[4], gsvTmpBest[4];
static uint32_t gsvSeenMs[4];
static void parseGsv(char *line) {
  int sys = !strncmp(line + 1, "GPGSV", 5) ? 0 : (!strncmp(line + 1, "BDGSV", 5) || !strncmp(line + 1, "GBGSV", 5)) ? 1
          : !strncmp(line + 1, "GLGSV", 5) ? 2 : !strncmp(line + 1, "GAGSV", 5) ? 3 : -1;
  if (sys < 0) return;
  char *f[24]; int n = 0; f[n++] = line;
  for (char *q = line; *q && n < 24; q++) if (*q == ',' || *q == '*') { *q = 0; f[n++] = q + 1; }
  if (n < 4) return;
  const int msg = atoi(f[2]), total = atoi(f[1]);
  if (msg == 1) { gsvTmpHeard[sys] = 0; gsvTmpBest[sys] = 0; }
  for (int i = 4; i + 3 < n; i += 4) {
    const int snr = atoi(f[i + 3]);
    if (*f[i] && snr > 0) { gsvTmpHeard[sys]++; if (snr > gsvTmpBest[sys]) gsvTmpBest[sys] = snr; }
  }
  if (msg == total) { gsvHeard[sys] = gsvTmpHeard[sys]; gsvBest[sys] = gsvTmpBest[sys]; gsvSeenMs[sys] = millis(); }
}
static int gnssHeard(int &best) {
  int h = 0; best = 0;
  for (int s = 0; s < 4; s++) {
    if (millis() - gsvSeenMs[s] > 5000) continue;
    h += gsvHeard[s]; if (gsvBest[s] > best) best = gsvBest[s];
  }
  return h;
}

static void showStatus();
static uint32_t motorScreenUntilMs = 0;   // motor screens stay up this long before the status screen returns
#define MOTOR_SCREEN_HOLD_MS 1000

// Battery voltage, measured at start-up and then every 10 minutes (BATT_CHECK_MS).
static uint16_t battMv() {
#if FAKE_BATTERY
  return 3300 + (uint16_t)FAKE_BATTERY_PCT * 850 / 100;     // fake level (LM2596 feeds the board)
#endif
  if (!battMvCache || millis() - battReadMs > BATT_CHECK_MS) {
    battMvCache = batteryMv();
    battReadMs = millis();
    LOG("[batt] %u mV, %u %%\n", battMvCache, batteryPercent(battMvCache));
  }
  return battMvCache;
}

static void feedGps() {
#if VF_BENCH
  benchGpsFeed(gps, DEVICE_ID);        // simulated L76K: NMEA from a walk in Parc de Milan
#else
  static char line[120];
  static uint8_t len = 0;
  while (GPSSerial.available()) {
    const char c = GPSSerial.read();
    gps.encode(c);
    if (c == '$') len = 0;
    if (c == '\r' || c == '\n') { if (len > 6) { line[len] = 0; parseGsv(line); } len = 0; }
    else if (len < sizeof(line) - 1) line[len++] = c;
  }
#endif
#if VF_DEBUG
  static uint32_t lastShow = 0;                // keep the screen live while searching / waiting
  if (!motorBusy && millis() - lastShow >= OLED_REFRESH_MS) { lastShow = millis(); showStatus(); }
#endif
}

// Wait while still reading GPS. Returns early if wakeOnRadio and DIO1 fired.
static void waitMs(uint32_t ms, bool wakeOnRadio = false) {
  const uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    feedGps();
    if (wakeOnRadio && radioIrq) return;
    delay(2);
  }
}

// days since 1970-01-01 for a civil date (Howard Hinnant's algorithm)
static int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return (int64_t)era * 146097 + (int64_t)doe - 719468;
}

static void loadDefaultsConfig() {
  cfg = {0, DEF_REPORT_PERIOD_S, DEF_NEAR_DIST_M, DEF_BELL_ENABLED, DEF_CUE_MAX_S,
         DEF_CUE_PAUSE_S, DEF_MAX_EPISODES, DEF_ESCAPE_DIST_M};
}

static void loadFromFlash() {
  prefs.begin("vf", true);
  if (prefs.getBytesLength("cfg") == sizeof(cfg)) prefs.getBytes("cfg", &cfg, sizeof(cfg));
  else loadDefaultsConfig();
  if (prefs.getBytesLength("fence") == sizeof(fence)) prefs.getBytes("fence", &fence, sizeof(fence));
  else fence.count = 0;
  st.mode = prefs.getUChar("mode", VF_MODE_AUTO);
  cowNameVer = prefs.getUChar("nameVer", 0) & VF_NAME_VER_MASK;
  cowName[0] = 0;
  if (cowNameVer && prefs.isKey("name")) prefs.getString("name", cowName, sizeof(cowName));
  prefs.end();
  LOG("[nvs] cfg v%u, fence v%u (%u pts)\n", cfg.ver, fence.version, fence.count);
}
static void saveConfig() { prefs.begin("vf", false); prefs.putBytes("cfg", &cfg, sizeof(cfg)); prefs.end(); }
static void saveMode()   { prefs.begin("vf", false); prefs.putUChar("mode", st.mode); prefs.end(); }
static void saveName()   { prefs.begin("vf", false); prefs.putString("name", cowName); prefs.putUChar("nameVer", cowNameVer); prefs.end(); }
static void saveFence()  { prefs.begin("vf", false); prefs.putBytes("fence", &fence, sizeof(fence)); prefs.end(); }

static void queueEvent(uint8_t ev) {
  if (st.nEvents >= 4) { memmove(&st.events[0], &st.events[1], sizeof(PendingEvent) * 3); st.nEvents = 3; }
  st.events[st.nEvents++] = {ev, 0, 0};
  LOG("[evt] queued %u\n", ev);
}

// =============================================================================
//  Bell = worm-gear motor on the bell wire (DRI0044 driver, DIR + PWM)
//  ring = true : cow outside -> release the wire, bell rings
//  ring = false: cow inside  -> tighten the wire, bell silent
//  The motor stops when the INA219 current stays above MOTOR_STOP_MA (wire at the end),
//  or at the latest after MOTOR_RELEASE_MS (ring) / MOTOR_SILENCE_MS (silent).
// =============================================================================
static void motorShow3(const char *big, const char *small, const char *small2) {
#if VF_DEBUG && !VF_BENCH
  motorScreenUntilMs = millis() + MOTOR_SCREEN_HOLD_MS;
  display.clear();
  display.setFont(ArialMT_Plain_24);
  display.drawString(0, 2, big);
  display.setFont(ArialMT_Plain_10);
  display.drawString(0, 34, small);
  if (small2) display.drawString(0, 48, small2);
  display.display();
#endif
}

static void motorShow(const char *big, const char *small) { motorShow3(big, small, nullptr); }

static void motorStop() {
  ledcWrite(PIN_MOTOR_PWM, 0);
  ledcDetach(PIN_MOTOR_PWM);
  pinMode(PIN_MOTOR_PWM, OUTPUT);
  digitalWrite(PIN_MOTOR_PWM, LOW);              // PWM LOW = motor off
  digitalWrite(PIN_MOTOR_DIR, LOW);
}

static uint32_t motorStopMs = 0;                 // when the motor last stopped (reverse delay)

// Returns false if the move was refused (no sensor / current already high): the bell
// state is then unchanged and setBell() tries again on a later loop.
static bool motorMove(bool ring, uint32_t overrideMs = 0);
static bool motorMove(bool ring, uint32_t overrideMs) {
  const uint32_t full = 255UL * MOTOR_DUTY_PCT / 100;
  const uint32_t runMs = overrideMs ? overrideMs : (ring ? MOTOR_RELEASE_MS : MOTOR_SILENCE_MS);
  // pause between two moves (direction change), as in the bench test
  while (motorStopMs && millis() - motorStopMs < MOTOR_REVERSE_DELAY_MS) { feedGps(); delay(2); }
#if USE_INA
#if !VF_DEBUG
  vextOn();                                      // Ve powers the INA219 (off in field mode)
#endif
  const bool ina = inaBegin(PIN_INA_SDA, PIN_INA_SCL);   // finds it, writes its config
  if (!ina) {
    LOG("[motor] INA219 NOT FOUND (check SDA 47 / SCL 33 / Ve)%s\n", MOTOR_REQUIRE_SENSOR ? " - motor disabled" : " - timer only");
#if MOTOR_REQUIRE_SENSOR
    motorShow("SENSOR ERR", "INA219 missing: motor off");
#if !VF_DEBUG
    vextOff();
#endif
    return false;
#endif
  }
  int32_t startPkMa = 0, runPkMa = 0, lastMa = 0;
  uint8_t overCount = 0;
  if (ina) {                                     // START BLOCKED: current already high before starting
    const int32_t ma0 = inaCurrentMa();
    const int32_t a0 = (ma0 == INT32_MIN) ? INT32_MAX : (ma0 < 0 ? -ma0 : ma0);
    if (a0 >= MOTOR_STOP_MA) {
      LOG("[motor] START BLOCKED: %s\n", ma0 == INT32_MIN ? "sensor read failed" : "current already >= limit");
      motorShow("BLOCKED", ma0 == INT32_MIN ? "sensor read failed" : "current already high");
      inaSleep();
#if !VF_DEBUG
      vextOff();
#endif
      return false;
    }
  }
#endif
  const char *why = "time";
  gpio_hold_dis((gpio_num_t)PIN_MOTOR_DIR);
  gpio_hold_dis((gpio_num_t)PIN_MOTOR_PWM);
  pinMode(PIN_MOTOR_DIR, OUTPUT);
  digitalWrite(PIN_MOTOR_DIR, ring ? MOTOR_DIR_RING : MOTOR_DIR_SILENCE);
  ledcAttach(PIN_MOTOR_PWM, MOTOR_PWM_HZ, 8);
  motorShow("Motor ON", ring ? "releasing: bell rings" : "clamping: bell silent");
  LOG("[motor] ON %s for %u ms\n", ring ? "release (ring)" : "clamp (silent)", (unsigned)runMs);

  motorBusy = true;
  const uint32_t t0 = millis();
  while (millis() - t0 < runMs) {
    const uint32_t t = millis() - t0;
    const uint32_t duty = (t < MOTOR_RAMP_MS) ? full * (t + 1) / MOTOR_RAMP_MS : full;   // soft start
    ledcWrite(PIN_MOTOR_PWM, duty);
#if USE_INA
    if (ina) {
      const int32_t ma = inaCurrentMa();
      if (ma == INT32_MIN) { why = "sensor error"; break; }   // lost the sensor: stop at once
      const int32_t a = ma < 0 ? -ma : ma;         // either direction
      lastMa = a;
      if (t < MOTOR_INRUSH_MS) {                   // start-up window: measure only
        if (a > startPkMa) startPkMa = a;
        overCount = 0;
      } else {
        if (a > runPkMa) runPkMa = a;
        if (a >= MOTOR_STOP_MA) {
          if (++overCount >= MOTOR_STOP_SAMPLES) { why = "overcurrent"; break; }
        } else {
          overCount = 0;
        }
      }
    }
#endif
    feedGps();
    delay(2);
  }
  motorStop();
  motorBusy = false;
  motorStopMs = millis();
  const uint32_t ranMs = millis() - t0;
#if USE_INA
  if (ina) {
    const uint16_t packMv = inaBusMv();
    LOG("[motor] OFF after %lu ms (%s) - start peak %ld mA, run peak %ld mA, last %ld mA, pack %.2f V\n",
        (unsigned long)ranMs, why, (long)startPkMa, (long)runPkMa, (long)lastMa, packMv / 1000.0f);
    char l1[32], l2[32];
    snprintf(l1, sizeof(l1), "%s after %.1f s", why, ranMs / 1000.0f);
    snprintf(l2, sizeof(l2), "start %.2f A  run %.2f A", startPkMa / 1000.0f, runPkMa / 1000.0f);
    motorShow3("Motor OFF", l1, l2);
    inaSleep();
  } else {
    LOG("[motor] OFF after %lu ms (time, no INA219)\n", (unsigned long)ranMs);
    motorShow("Motor OFF", "no INA219: timer only");
  }
#if !VF_DEBUG
  vextOff();
#endif
#else
  LOG("[motor] OFF after %lu ms (%s)\n", (unsigned long)ranMs, why);
  motorShow("Motor OFF", ring ? "bell free (ringing)" : "bell clamped (silent)");
#endif
  if (!strcmp(why, "sensor error")) { st.motorKnown = false; return false; }
  st.servoRing = ring;
  st.motorKnown = true;  // commanded position, not physical position feedback
  return true;
}

// Single sequence per cold boot or loss episode. A fault is latched, never retried in a loop.
static void calibrateMotor() {
  st.failsafeActive = true;
  st.motorKnown = false;
  soundUntilMs = 0;
  LOG("[failsafe] calibration start\n");
  const bool ok = motorMove(true, CALIBRATION_RELEASE_MS) &&
                  motorMove(false, MOTOR_SILENCE_MS) && motorMove(true, MOTOR_RELEASE_MS);
  st.calibrationFault = !ok;
  st.motorKnown = ok;
  if (ok) {
    bellOn = true; st.servoRing = true;
#if VF_BENCH
    digitalWrite(PIN_LED, HIGH);
#endif
  }
  else { motorStop(); LOG("[failsafe] calibration failed; reset after inspection\n"); }
  LOG("[failsafe] calibration %s\n", ok ? "done" : "failed");
}

static void serviceFailsafe() {
  if (!st.failsafeActive && !linkFresh()) calibrateMotor();
  if (st.failsafeActive && linkFresh() && !st.calibrationFault) {
    st.failsafeActive = false;
    LOG("[failsafe] gateway recovered\n");
  }
}

static bool soundActive() { return soundUntilMs && (int32_t)(soundUntilMs - millis()) > 0; }

static void setBell(bool on) {
  if (st.failsafeActive || st.calibrationFault || !linkFresh()) return;
  if (soundActive()) on = true;                                  // farmer pressed "Ring now"
  else if (on && (cfg.bellEnabled != VF_BELLS_ON || st.mode == VF_MODE_SILENT)) on = false;
  if (st.motorKnown && on == bellOn) return;
  bellOn = on;
#if VF_BENCH
  digitalWrite(PIN_LED, on ? HIGH : LOW);   // bench: on-board LED = bell ringing
#endif
  if (!motorMove(on)) {                     // refused (sensor error / blocked): try again next loop
    bellOn = !on;
    return;
  }
  LOG("[bell] %s\n", on ? "RING" : "silent");
}

// Herd switch (CONFIG), per-collar mode and "ring now" can change at any
// downlink; this applies them once per loop (not inside the receive window).
static void applyBellPolicy() {
  if (soundUntilMs && !soundActive()) {
    soundUntilMs = 0;
    LOG("[bell] ring-now finished\n");
    setBell(st.zone == VF_ZONE_OUTSIDE);                         // keeps ringing if the cow is outside
  } else if (soundActive()) {
    setBell(true);
  } else if (bellOn && (cfg.bellEnabled != VF_BELLS_ON || st.mode == VF_MODE_SILENT)) {
    setBell(false);
  } else if (st.zone == VF_ZONE_OUTSIDE) {
    setBell(true);                                               // bells switched on again
  }
}

// =============================================================================
//  GNSS (L76K, NMEA 9600 baud)
// =============================================================================
static void l76kCommand(const char *body) {
#if VF_BENCH
  return;                              // no GNSS module on the bench
#endif
  uint8_t cs = 0;
  for (const char *p = body; *p; p++) cs ^= *p;
  GPSSerial.printf("$%s*%02X\r\n", body, cs);
}

static void gnssPowerOn() {
#if VF_BENCH
  return;                              // GNSS is simulated (see bench_esp32.h)
#endif
  gpio_hold_dis((gpio_num_t)PIN_GNSS_EN);
  gpio_hold_dis((gpio_num_t)PIN_GNSS_WAKE);
  gpio_hold_dis((gpio_num_t)PIN_GNSS_RST);
  pinMode(PIN_GNSS_RST, OUTPUT);  digitalWrite(PIN_GNSS_RST, HIGH);
  pinMode(PIN_GNSS_WAKE, OUTPUT); digitalWrite(PIN_GNSS_WAKE, HIGH);
  pinMode(PIN_GNSS_EN, OUTPUT);   digitalWrite(PIN_GNSS_EN, LOW);     // LOW = on
  GPSSerial.begin(GNSS_BAUD, SERIAL_8N1, PIN_GNSS_RX, PIN_GNSS_TX);
}

static bool getFix(uint32_t timeoutMs) {
  const uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    feedGps();
    if (gps.date.isValid() && gps.time.isValid() && gps.date.year() >= 2024 && gps.time.isUpdated()) {
      const int64_t days = daysFromCivil(gps.date.year(), gps.date.month(), gps.date.day());
      const uint64_t sec = (uint64_t)days * 86400ULL + gps.time.hour() * 3600UL +
                           gps.time.minute() * 60UL + gps.time.second();
      setEpoch(sec * 1000ULL + gps.time.centisecond() * 10UL + gps.time.age());
    }
    if (gps.location.isUpdated() && gps.location.isValid() && gps.location.age() < 1500 &&
        gps.hdop.isValid() && gps.hdop.hdop() <= GNSS_MAX_HDOP && gps.satellites.value() >= 4) {
      st.lat = lround(gps.location.lat() * 1e7);
      st.lon = lround(gps.location.lng() * 1e7);
      st.sats = gps.satellites.value();
      const float accM = gps.hdop.hdop() * 2.5f;           // rough horizontal accuracy
      st.hAccDm = accM * 10 > 254 ? 255 : (uint8_t)(accM * 10);
      st.fixValid = true;
      LOG("[gnss] fix %.6f %.6f  sats %u  hdop %.1f  (%lu ms)\n",
          st.lat * 1e-7, st.lon * 1e-7, st.sats, gps.hdop.hdop(), millis() - t0);
      return true;
    }
    delay(5);
  }
  st.fixValid = false;
  LOG("[gnss] no fix within %lu ms (sats %u)\n", timeoutMs, (unsigned)gps.satellites.value());
  return false;
}

// Square test fence around the first fix (only if no real fence is stored).
static void maybeCreateTestFence() {
#if TEST_FENCE_ENABLED
  if (fence.valid() || !st.fixValid) return;
  const double dLat = TEST_FENCE_HALF_M / 111320.0;
  const double dLon = TEST_FENCE_HALF_M / (111320.0 * cos(st.lat * 1e-7 * M_PI / 180.0));
  const int32_t a = lround(dLat * 1e7), o = lround(dLon * 1e7);
  fence.version = 0;
  fence.count = 4;
  fence.pts[0] = {st.lat - a, st.lon - o};
  fence.pts[1] = {st.lat - a, st.lon + o};
  fence.pts[2] = {st.lat + a, st.lon + o};
  fence.pts[3] = {st.lat + a, st.lon - o};
  LOG("[fence] TEST fence created: square +/-%d m around %.6f, %.6f\n", TEST_FENCE_HALF_M, st.lat * 1e-7, st.lon * 1e-7);
#endif
}

// =============================================================================
//  Radio
// =============================================================================
static bool airtimeAllowed(size_t len, bool urgent) {
  const uint32_t hour = (uint32_t)(elapsedMs() / 3600000ULL);  // works without GNSS time
  if (hour != st.airtimeHour) { st.airtimeHour = hour; st.airtimeMsThisHour = 0; }
  const uint32_t toa = vfTimeOnAirMs(len);
  if (!urgent && st.airtimeMsThisHour + toa > 3600UL * DUTY_LIMIT_PERMILLE) return false;
  st.airtimeMsThisHour += toa;
  return true;
}

static void handleDownlink(const uint8_t *buf, size_t len);

// Transmit, then listen for the gateway's replies. True if 'ackSeq' was acked.
static bool sendAndListen(const uint8_t *buf, size_t len, int ackSeq = -1) {
  if (vfTransmit(buf, len) != RADIOLIB_ERR_NONE) { LOG("[lora] tx fail\n"); return false; }
  st.txCount++;
  bool acked = false;
  for (int rx = 0; rx < 10; rx++) {           // ACK, CONFIG and up to 4 FENCE chunks
    radioIrq = false;
    vfStartReceive();
    waitMs(VF_RX_WINDOW_MS, true);
    if (!radioIrq) break;                      // nothing came
    radioIrq = false;
    uint8_t in[256];
    const size_t n = radio.getPacketLength();
    if (n == 0 || n > sizeof(in) || radio.readData(in, n) != RADIOLIB_ERR_NONE) break;
    st.rxCount++;
    if (n == sizeof(VfAck) && in[0] == VF_MSG_ACK && ackSeq >= 0) {
      const VfAck *a = (const VfAck *)in;
      if (a->h.netId == NET_ID && a->h.deviceId == DEVICE_ID && a->ackSeq == (uint8_t)ackSeq) acked = true;
    }
    handleDownlink(in, n);
  }
  radio.standby();
  return acked;
}

static void handleDownlink(const uint8_t *buf, size_t len) {
  if (len < sizeof(VfHeader)) return;
  const VfHeader *h = (const VfHeader *)buf;
  if (h->netId != NET_ID) return;
  if (h->deviceId != DEVICE_ID && h->deviceId != VF_BROADCAST_ID) return;

  // Only valid, addressed gateway messages can reset the fail-safe timer.
  bool valid = false;
  switch (h->type) {
    case VF_MSG_ACK: valid = len == sizeof(VfAck); break;
    case VF_MSG_CONFIG: valid = len == sizeof(VfConfig); break;
    case VF_MSG_MODE: valid = len == sizeof(VfMode); break;
    case VF_MSG_NAME: valid = len >= sizeof(VfName) - VF_NAME_MAX && len <= sizeof(VfName); break;
    case VF_MSG_FENCE: {
      if (len < vfFenceChunkLen(0)) break;
      const VfFenceChunk *c = (const VfFenceChunk *)buf;
      valid = c->count > 0 && c->count <= VF_FENCE_CHUNK_PTS && len == vfFenceChunkLen(c->count) &&
              c->totalPts >= 3 && c->totalPts <= VF_MAX_FENCE_POINTS && c->firstIdx + c->count <= c->totalPts;
      break;
    }
    default: break;
  }
  if (!valid) return;
  st.linkSeen = true;
  st.lastGatewayRx = elapsedMs();
  switch (h->type) {
    case VF_MSG_ACK: {
      const VfAck *a = (const VfAck *)buf;
      for (uint8_t i = 0; i < st.nEvents; i++)
        if (st.events[i].seq == a->ackSeq && st.events[i].tries > 0) {
          LOG("[evt] %u acked\n", st.events[i].event);
          memmove(&st.events[i], &st.events[i + 1], sizeof(PendingEvent) * (st.nEvents - i - 1));
          st.nEvents--;
          break;
        }
      break;
    }
    case VF_MSG_CONFIG: {
      if (len < sizeof(VfConfig)) return;
      const VfConfig *c = (const VfConfig *)buf;
      if (c->cfgVer == cfg.ver) return;
      cfg.ver = c->cfgVer;
      const uint16_t period = c->reportPeriodS;
      cfg.reportPeriodS = period < 2 ? 2 : period;
      cfg.nearDistM = c->nearDistM;  cfg.bellEnabled = c->bellEnabled;
      cfg.cueMaxS = c->cueMaxS;      cfg.cuePauseS = c->cuePauseS;
      cfg.maxEpisodes = c->maxEpisodes; cfg.escapeDistM = c->escapeDistM;
      saveConfig();
      st.nextSlotMs = 0;
      LOG("[cfg] v%u period %u s, bell %u\n", cfg.ver, cfg.reportPeriodS, cfg.bellEnabled);
      break;
    }
    case VF_MSG_MODE: {
      if (len < sizeof(VfMode)) return;
      const VfMode *m = (const VfMode *)buf;
      if (m->mode <= VF_MODE_SILENT && m->mode != st.mode) { st.mode = m->mode; saveMode(); }
      const uint16_t s = m->ringS > SOUND_MAX_S ? SOUND_MAX_S : m->ringS;
      soundUntilMs = (s && st.mode != VF_MODE_SILENT) ? (millis() + s * 1000UL) | 1 : 0;
      LOG("[bell] mode %s%s\n", st.mode == VF_MODE_SILENT ? "SILENT" : "AUTO", soundUntilMs ? ", ring now" : "");
      break;
    }
    case VF_MSG_NAME: {
      const VfName *m = (const VfName *)buf;
      const uint8_t ver = m->nameVer & VF_NAME_VER_MASK;
      const size_t n = len - (sizeof(VfName) - VF_NAME_MAX);
      if (ver == cowNameVer && strlen(cowName) == n && !memcmp(cowName, m->name, n)) break;   // already have it
      memcpy(cowName, m->name, n);
      cowName[n] = 0;
      cowNameVer = ver;
      saveName();
      LOG("[name] %s\n", n ? cowName : "(built-in)");
      break;
    }
    case VF_MSG_FENCE: {
      const VfFenceChunk *c = (const VfFenceChunk *)buf;
      if (len < vfFenceChunkLen(0) || c->count > VF_FENCE_CHUNK_PTS || len < vfFenceChunkLen(c->count) ||
          c->totalPts < 3 || c->totalPts > VF_MAX_FENCE_POINTS || c->firstIdx + c->count > c->totalPts) return;
      if (staging.version != c->fenceVer || staging.count != c->totalPts) {
        staging.version = c->fenceVer; staging.count = c->totalPts; stagingMask = 0;
      }
      for (uint8_t i = 0; i < c->count; i++) {
        staging.pts[c->firstIdx + i] = c->pts[i];
        stagingMask |= (1UL << (c->firstIdx + i));
      }
      const uint32_t full = (c->totalPts >= 32) ? 0xFFFFFFFFUL : ((1UL << c->totalPts) - 1);
      if (stagingMask == full) {
        fence = staging;
        saveFence();
        st.zone = VF_ZONE_UNKNOWN; st.outsideCount = 0; st.episodes = 0;
        LOG("[fence] v%u installed, %u points\n", fence.version, fence.count);
      }
      break;
    }
    default: break;
  }
}

// =============================================================================
//  Uplinks
// =============================================================================
static void buildPosition(VfPosition &p, uint8_t event) {
  memset(&p, 0, sizeof(p));
  p.h = {event ? (uint8_t)VF_MSG_EVENT : (uint8_t)VF_MSG_POSITION, NET_ID, DEVICE_ID, ++st.seq};
  const uint16_t mv = battMv();
  p.flags = (st.fixValid ? VF_FLAG_FIX_VALID : 0) | (bellOn ? VF_FLAG_BELL_ON : 0) |
            (batteryPercent(mv) < LOW_BATT_PCT ? VF_FLAG_LOW_BATT : 0) | (fence.valid() ? 0 : VF_FLAG_NO_FENCE) |
            (st.zone << VF_FLAG_ZONE_SHIFT);
  if (!st.motorKnown) p.flags |= VF_FLAG_MOTOR_UNKNOWN;
  p.lat = st.lat; p.lon = st.lon;
  p.fenceDistM = st.distM;
  p.battMv = mv;
  p.tempC = (int8_t)temperatureRead();
  p.sats = st.sats; p.hAccDm = st.hAccDm;
  p.fenceVer = fence.version; p.cfgVer = cfg.ver;
  p.event = event;
  p.mode = st.mode | (cowNameVer << VF_NAME_VER_SHIFT) | (soundActive() ? VF_MODE_SOUNDING : 0);
}

static void flushEvents() {
  while (st.nEvents > 0) {
    PendingEvent &e = st.events[0];
    if (e.tries >= EVENT_RETRIES) { LOG("[evt] %u not acked, rides in next report\n", e.event); return; }
    VfPosition p;
    buildPosition(p, e.event);
    e.seq = p.h.seq;
    e.tries++;
    waitMs(random(0, 1500 * e.tries));
    if (!airtimeAllowed(sizeof(p), true)) return;
    LOG("[evt] send %u (try %u)\n", e.event, e.tries);
    sendAndListen((uint8_t *)&p, sizeof(p), p.h.seq);
    if (st.nEvents && st.events[0].seq == p.h.seq) continue;   // not acked -> retry
  }
}

// Fast mode: within nearDistM of the fence, outside, or "ring now" active.
// GPS every FAST_FIX_INTERVAL_MS and a report every FAST_REPORT_PERIOD_S.
static bool fastMode() { return st.zone == VF_ZONE_NEAR || st.zone == VF_ZONE_OUTSIDE || st.outsideCount > 0 || soundActive(); }

static uint16_t reportPeriodS() {
  return (fastMode() && FAST_REPORT_PERIOD_S < cfg.reportPeriodS) ? FAST_REPORT_PERIOD_S : cfg.reportPeriodS;
}

static uint64_t computeNextSlot(uint64_t nowMs) {
  const uint64_t period = (uint64_t)reportPeriodS() * 1000ULL;
  const uint32_t nSlots = period / VF_SLOT_MS;
  const uint64_t offset = (uint64_t)(DEVICE_ID % nSlots) * VF_SLOT_MS;
  uint64_t slot = (nowMs / period) * period + offset;
  while (slot < nowMs + 100) slot += period;
  return slot;
}

static void sendPeriodicReport() {
  if (st.haveTime) {
    const uint64_t now = nowEpochMs();
    if (st.nextSlotMs > now && st.nextSlotMs - now < 60000) waitMs((uint32_t)(st.nextSlotMs - now));
  }
  const uint8_t ev = st.nEvents ? st.events[0].event : VF_EVT_NONE;
  VfPosition p;
  buildPosition(p, ev);
  if (ev) { st.events[0].seq = p.h.seq; st.events[0].tries = 1; }
  if (airtimeAllowed(sizeof(p), false)) {
    LOG("[lora] report seq %u zone %u dist %d m\n", p.h.seq, st.zone, st.distM);
    sendAndListen((uint8_t *)&p, sizeof(p), ev ? p.h.seq : -1);
  }
  st.nextSlotMs = st.haveTime ? computeNextSlot(nowEpochMs() + 1000) : 0;
}

// =============================================================================
//  Fence state machine + bell cue
// =============================================================================
static void updateZone() {
  if (!fence.valid()) {
    st.distM = INT16_MAX;
    st.zone = VF_ZONE_UNKNOWN;
    st.outsideCount = 0;
    setBell(false);
    return;
  }
  if (!st.fixValid) { st.outsideCount = 0; return; } // require consecutive valid outside fixes
  const double d = geo::signedDistance(fence, st.lat, st.lon);
  const long dl = lround(d);
  st.distM = (int16_t)(dl < -32000 ? -32000 : (dl > 32000 ? 32000 : dl));
  const uint8_t prev = st.zone;

  if (d < 0) {                                           // outside
    if (prev != VF_ZONE_OUTSIDE) {
      if (++st.outsideCount < OUTSIDE_CONFIRM_FIXES) return;
      st.zone = VF_ZONE_OUTSIDE;
      queueEvent(VF_EVT_EXIT);
    }
    setBell(true);                                       // rings as long as the cow is outside
    return;                                              // (unless the farmer switched bells off)
  }
  st.outsideCount = 0;                                   // inside
  if (prev == VF_ZONE_OUTSIDE) {
    if (d < ZONE_HYSTERESIS_M) { setBell(true); return; }   // must be 1 m back inside
    queueEvent(VF_EVT_RETURN);
  }
  setBell(false);                                        // ("Ring now" keeps it ringing)
  st.zone = (d < cfg.nearDistM) ? VF_ZONE_NEAR : VF_ZONE_INSIDE;
}

// =============================================================================
//  Display (bench mode only)
// =============================================================================
// Cow names, the same list as on the website (collar 1 = Maple, 2 = Clover, ...).
static const char *const COW_NAMES[] = {"Maple", "Clover", "Daisy", "Bella", "Luna", "Moka", "Rosie", "Hazel", "Willow", "Pearl",
                                        "Ginger", "Poppy", "Honey", "Olive", "Ruby", "Fern", "Tulip", "Nora", "Lily", "Bluebell"};
// Screen (name in a big font):
//   1.Maple
//   ------------------
//   GPS ON  INSIDE 12 m   (GPS OFF without a position; GPS ON  NO FENCE)
//   Sound AUTO            (Sound ON / OFF / NIGHT / AUTO)
//   Battery 76 %  LoRa ok
static void showStatus() {
#if VF_DEBUG
  if (motorScreenUntilMs && (int32_t)(motorScreenUntilMs - millis()) > 0) return;   // motor screen still showing
  const bool out = st.zone == VF_ZONE_OUTSIDE || st.zone == VF_ZONE_ESCAPED;
  const char *zone = !fence.valid() ? "NO FENCE" : out ? "OUTSIDE" : "INSIDE";
  display.clear();
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  const String title = String(DEVICE_ID) + "." + (cowName[0] ? cowName : COW_NAMES[(DEVICE_ID + 19) % 20]);
  display.setFont(ArialMT_Plain_24);                                            // long names: smaller letters
  int titleY = -2;
  if (display.getStringWidth(title) > 128) { display.setFont(ArialMT_Plain_16); titleY = 4; }
  if (display.getStringWidth(title) > 128) { display.setFont(ArialMT_Plain_10); titleY = 8; }
  display.drawString(0, titleY, title);
  display.drawHorizontalLine(0, 25, 128);                                       // line under the name
  display.setFont(ArialMT_Plain_10);
  String where = "GPS OFF";                                                     // no position: inside/outside unknown
  if (st.fixValid) {
    where = String("GPS ON  ") + zone;
    if (fence.valid() && st.distM != INT16_MAX) where += " " + String(abs(st.distM)) + " m";
  }
  display.drawString(0, 26, where);
  // Sound: ON = ringing now, OFF = switched off, NIGHT = silent hours, AUTO = rings if the cow leaves
  const char *sound = !st.motorKnown ? "--" : bellOn ? "ON" : (st.mode == VF_MODE_SILENT || cfg.bellEnabled == VF_BELLS_OFF) ? "OFF"
                    : cfg.bellEnabled == VF_BELLS_NIGHT ? "NIGHT" : "AUTO";
  display.drawString(0, 39, String("Sound ") + sound);
  const uint16_t mv = battMv();
  display.drawString(0, 52, "Battery " + String(batteryPercent(mv)) + " %  " +
                            (st.txCount == 0 ? "LoRa ..." : linkFresh() ? "LoRa ok" : "LoRa --"));
  display.display();
#endif
}

// =============================================================================
//  Deep sleep (field mode). In bench mode we just wait, so USB stays alive.
// =============================================================================
static void sleepUntilNextSlot() {
  uint64_t sleepMs = 60000;
  if (st.haveTime && st.nextSlotMs) {
    const uint64_t now = nowEpochMs();
    const uint64_t wake = st.nextSlotMs - GNSS_LEAD_S * 1000ULL;
    sleepMs = (wake > now) ? (wake - now) : 1000;
  }
#if VF_DEBUG
  if (sleepMs > 5000) LOG("[sleep] bench mode: waiting %llu ms (no deep sleep)\n", sleepMs);
  showStatus();
  waitMs((uint32_t)sleepMs);
#else
  st.elapsedAtWake = elapsedMs() + sleepMs;
  st.epochMsAtSleep = nowEpochMs();
  st.sleepMs = sleepMs;
  radio.sleep();
  femSleep();
  // freeze outputs: motor off (PWM + DIR low), GNSS on (or off)
  digitalWrite(PIN_MOTOR_PWM, LOW);
  digitalWrite(PIN_MOTOR_DIR, LOW);
  gpio_hold_en((gpio_num_t)PIN_MOTOR_PWM);
  gpio_hold_en((gpio_num_t)PIN_MOTOR_DIR);
  digitalWrite(PIN_GNSS_EN, GNSS_OFF_IN_SLEEP ? HIGH : LOW);
  gpio_hold_en((gpio_num_t)PIN_GNSS_EN);
  gpio_hold_en((gpio_num_t)PIN_GNSS_WAKE);
  gpio_hold_en((gpio_num_t)PIN_GNSS_RST);
  digitalWrite(PIN_LED, LOW);
  vextOff();
  gpio_hold_en((gpio_num_t)PIN_VEXT);
  gpio_deep_sleep_hold_en();
  esp_sleep_enable_timer_wakeup(sleepMs * 1000ULL);
  esp_deep_sleep_start();
#endif
}

// =============================================================================
void setup() {
  const bool wokeFromSleep = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER;
  gpio_hold_dis((gpio_num_t)PIN_MOTOR_PWM);
  gpio_hold_dis((gpio_num_t)PIN_MOTOR_DIR);
  gpio_hold_dis((gpio_num_t)PIN_VEXT);
  pinMode(PIN_MOTOR_PWM, OUTPUT); digitalWrite(PIN_MOTOR_PWM, LOW);   // motor off first
  pinMode(PIN_MOTOR_DIR, OUTPUT); digitalWrite(PIN_MOTOR_DIR, LOW);
  pinMode(PIN_LED, OUTPUT);
  setCpuFrequencyMhz(80);

#if VF_DEBUG
  Serial.begin(115200);
  delay(1500);                                  // no while(!Serial): never block without USB
  vextOn();
  pinMode(PIN_OLED_RST, OUTPUT);
  digitalWrite(PIN_OLED_RST, LOW); delay(20); digitalWrite(PIN_OLED_RST, HIGH); delay(20);
  display.init();
  display.flipScreenVertically();
  display.setFont(ArialMT_Plain_10);
#else
  vextOff();
#endif

  const uint64_t mac = ESP.getEfuseMac();
  DEVICE_ID = DEVICE_ID_FIXED ? DEVICE_ID_FIXED : (uint16_t)(((mac >> 32) & 0xFFFF) % 299) + 1;

  const bool coldBoot = (st.magic != STATE_MAGIC) || !wokeFromSleep;
  if (coldBoot) {
    memset(&st, 0, sizeof(st));
    st.magic = STATE_MAGIC;
    staging.version = 0; staging.count = 0; stagingMask = 0;
    loadFromFlash();
    queueEvent(VF_EVT_BOOT);
    LOG("\n=== collar %u boot (net 0x%02X) ===\n", DEVICE_ID, NET_ID);
  } else if (st.epochMsAtSleep) {
    setEpoch(st.epochMsAtSleep + st.sleepMs);
  }
  randomSeed(esp_random());

  gnssPowerOn();
  if (coldBoot) { delay(300); l76kCommand("PCAS04,7"); }   // GPS + BeiDou + GLONASS
  const int16_t rs = vfRadioBegin(onRadioIrq);
  LOG("[lora] %s (%d), front end %s\n", rs == RADIOLIB_ERR_NONE ? "ok" : "FAILED", rs, femName());
  bellOn = st.servoRing;
  if (coldBoot) calibrateMotor();
  nextUnslottedMs = millis() + random(0, 1200);
}

void loop() {
  static bool wasFast = false;
  const uint32_t loopStart = millis();
  const bool fast = fastMode();
  const bool quick = cfg.reportPeriodS < 60;                  // short report period (test)
  serviceFailsafe();
  // Keep acquiring GNSS in short slices, never block LoRa for the 180 s cold-fix timeout.
  getFix((!st.fixValid || !st.haveTime || fast || quick || st.failsafeActive) ? 1500 : GNSS_FIX_TIMEOUT_MS);
  serviceFailsafe();

  maybeCreateTestFence();
  updateZone();
  const bool fastNow = fastMode();
  if (fastNow != wasFast) {                                   // report period changes: new slot
    wasFast = fastNow;
    if (st.haveTime) st.nextSlotMs = computeNextSlot(nowEpochMs());
    LOG("[mode] %s: GPS every %u ms, report every %u s\n", fastNow ? "FAST" : "normal",
        fastNow ? FAST_FIX_INTERVAL_MS : (unsigned)reportPeriodS() * 1000, (unsigned)reportPeriodS());
  }
  const uint8_t pct = batteryPercent(battMv());
  if (!st.lowBattSent && pct < LOW_BATT_PCT) { st.lowBattSent = true; queueEvent(VF_EVT_LOW_BATT); }
  if (st.lowBattSent && pct >= LOW_BATT_PCT + 5) st.lowBattSent = false;     // charged again (solar)

  if (st.haveTime && !st.nextSlotMs) st.nextSlotMs = computeNextSlot(nowEpochMs());
  flushEvents();
  // Report when this collar's slot is close. In fast mode a GPS reading comes every second,
  // so a slot less than 1 s away is sent now (waiting for it), not after the next reading.
  const uint32_t lead = fastNow ? FAST_FIX_INTERVAL_MS : 1500;
  if (!st.haveTime) {
    // No UTC yet: randomized, rate-limited heartbeat using the existing position packet.
    if ((int32_t)(millis() - nextUnslottedMs) >= 0) {
      sendPeriodicReport();
      nextUnslottedMs = millis() + NO_GPS_REPORT_MS + random(0, 400);
    }
  } else if (st.nextSlotMs && nowEpochMs() + lead >= st.nextSlotMs) sendPeriodicReport();
  serviceFailsafe();
  applyBellPolicy();
  showStatus();

  if (fastMode() || !st.fixValid || !st.haveTime || st.failsafeActive) { // also stay awake while acquiring GPS/link
    const uint32_t used = millis() - loopStart;
    if (used < FAST_FIX_INTERVAL_MS) waitMs(FAST_FIX_INTERVAL_MS - used);
  } else {
    sleepUntilNextSlot();                                     // well inside: GPS + report each period
  }
}
