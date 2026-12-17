# Alpine Virtual Fence – Heltec V4 prototype firmware

## Test setup 4 Dec 2026: worm-gear motor instead of the servo

One collar + one gateway, both Heltec V4, LoRa (`VF_BENCH 0`, `VF_RADIO_ESPNOW 0`).

* Collar power: 2 × 18650 in series (≈ 7.1 V) → 2 A fuse → LM2596 (4.1 V) → Heltec BAT socket,
  and the same pack → DRI0044 VM. Battery level on the website is FAKE (`FAKE_BATTERY_PCT` in
  `vf_collar/config.h`), because the board only sees the LM2596's 4.1 V.
* Motor: GW4632-370 6 V via DFRobot DRI0044. DIR = GPIO6 (J3-17), PWM = GPIO48 (J2-14),
  driver GND = J3-1, driver VCC not connected.
* Cow goes **outside** the fence → motor runs **2 s** (`MOTOR_RELEASE_MS`): bell released, rings.
  Cow comes back **inside** → motor runs **4 s** the other way (`MOTOR_SILENCE_MS`): bell clamped, silent.
  DIR HIGH = release, DIR LOW = clamp (tested 4 Dec). Swap HIGH/LOW in `config.h` if it goes the wrong way.
* The motor does not move at power-up (`MOTOR_MOVE_AT_BOOT 0`): start with the bell clamped.
* Motor stop: by current since 8 Dec (INA219, see below); `MOTOR_SILENCE_MS` / `MOTOR_RELEASE_MS` are the longest a move may take.
* Don't use GPIO26 for DIR: it's the built-in PSRAM's chip-select on the V4 and crashes the board.
* The gateway firmware is unchanged.

## Change 8 Dec 2026: adaptive GPS and report timing

| Where the cow is | GPS reading | Report to the gateway |
|---|---|---|
| More than 15 m inside the fence | every 4 s | every 4 s |
| Within 15 m of the fence, or outside | every 1 s | every 2 s |
| Crosses the fence (out or back in) | – | event sent at once |

* Collar `config.h`: `DEF_REPORT_PERIOD_S 4`, `DEF_NEAR_DIST_M 15`, `FAST_FIX_INTERVAL_MS 1000`,
  `FAST_REPORT_PERIOD_S 2` (replaces `NEAR_FIX_INTERVAL_MS` / `OUT_FIX_INTERVAL_MS`).
* Gateway `config.h`: `COLLAR_REPORT_PERIOD_S 4`. **Upload the gateway too**: it sends the 4 s period
  to the collar, and the collar keeps the last period it received.
* Reports stay at 2 s near the fence: every 1 s would use ~11 % airtime, over the 10 % legal limit.
* The serial log shows `[mode] FAST` / `[mode] normal` when the timing switches.

## Change 8 Dec 2026: INA219 current sensor (DFRobot Gravity SEN0291)

Wiring (second I2C bus, the OLED keeps GPIO17/18):

| Gravity INA219 | Heltec V4 |
|---|---|
| SDA | GPIO47 (J2 pin 13) |
| SCL | GPIO33 (J2 pin 12) |
| VCC | Ve (J2 pin 3, 3.3 V) |
| GND | GND (J2 pin 1) |
| Terminal input (+) | after the 2 A fuse (pack +) |
| Terminal output (−) | DRI0044 VM |
| Terminal GND | common GND |

* The I2C address (0x40 / 0x41 / 0x44 / 0x45, DIP switch) is found automatically.
* Collar (`vf_collar/config.h`): `MOTOR_CURRENT_STOP 1`, `MOTOR_STOP_MA 1200`, `MOTOR_STOP_SAMPLES 3`,
  `MOTOR_INRUSH_MS 300`. The motor stops when the current stays above 1.2 A (wire at the end), or
  at the latest after `MOTOR_RELEASE_MS` / `MOTOR_SILENCE_MS`. If the sensor isn't found, the collar
  runs on the timer alone and the log says `INA219 NOT FOUND`.
* Log after each move: `[motor] OFF after 1830 ms (current), peak 1260 mA`.
* **Test sketch `tests/T5_motor_current`**: shows current and pack voltage; PRG = one move
  (release / clamp alternately), Serial `r` / `c`; prints the current every 20 ms during a move.
  Use it to pick `MOTOR_STOP_MA` and to check how short `MOTOR_INRUSH_MS` can be.


```
heltec-v4/
├── common/                 shared headers (master copies)
│   ├── heltec_v4.h         pins, RF front end, battery, Vext
│   ├── vf_radio.h          LoRa setup (RadioLib 7.x and 8.x)
│   ├── protocol.h          packet formats, radio settings, TDMA
│   ├── geofence.h          point-in-polygon + signed distance
│   └── ina219.h            Gravity INA219 current sensor (motor stop)
├── tests/
│   ├── T1_board_check      display, LED, button, battery, radio + front end
│   ├── T2_lora_ping        same sketch on all boards: ping + RSSI/SNR
│   ├── T3_gps              L76K GNSS: satellites, fix, time to first fix
│   ├── T4_servo            TPS63020 + servo, finds LOCK/RING pulse widths (old servo setup)
│   ├── T5_motor_current    motor + INA219: current during a move, stop on current
│   └── T6_motor_sensor_bench  the 11 Dec bench test (Adafruit SSD1306 libraries)
├── vf_collar/              collar firmware  (edit config.h)
├── vf_gateway/             gateway firmware (edit config.h: hotspot + MQTT)
└── sync_common.sh          copies common/ into every sketch folder

common/bench_esp32.h       BENCH MODE: plain ESP32 stand-ins (pins, fake GPS walk, no OLED)
common/vf_radio_espnow.h   BENCH MODE: ESP-NOW instead of LoRa, same functions
```

Every sketch folder already contains its own copy of the headers, so each
folder opens directly in the Arduino IDE. If you change a file in `common/`,
run `sync_common.sh` (or copy the file by hand).

## Arduino IDE settings (all sketches)

1. Boards Manager: **esp32 by Espressif Systems**, version 3.3.x
   (board package URL `https://espressif.github.io/arduino-esp32/package_esp32_index.json`)
2. Tools → Board → esp32 → **Heltec WiFi LoRa 32(V4)**
3. Tools → **USB CDC On Boot: Enabled** (the V4 has native USB – without this the Serial Monitor stays empty)
4. Tools → Flash Size: **16MB**
5. Libraries (Library Manager): **RadioLib** (7.x or 8.x), **TinyGPSPlus**,
   **PubSubClient**, **ArduinoJson** (7.x), **ESP8266 and ESP32 OLED driver for SSD1306 displays** (ThingPulse)

Compiled and checked with esp32 core 3.3.12, RadioLib 8.0.0 and 7.8.1,
TinyGPSPlus 1.1.0, PubSubClient 2.8, ArduinoJson 7.4.3, ThingPulse SSD1306 4.6.2.
Not yet run on real hardware.

Upload fails ("Failed to connect")? Hold **PRG**, press and release **RST**, release PRG, upload again.

## Sending a fence / config to the collars (MQTT)

Publish **retained** JSON to `<TOPIC_PREFIX>/cmd/fence` and `<TOPIC_PREFIX>/cmd/config`
(e.g. with MQTT Explorer or MQTTX, broker from `vf_gateway/config.h`).

```json
{"type":"fence","version":1,
 "points":[[46.35000,7.15000],[46.35000,7.15050],[46.35030,7.15050],[46.35030,7.15000]]}
```

```json
{"type":"config","version":1,"reportPeriodS":60,"nearDistM":15,
 "bellEnabled":true,"cueMaxS":20,"cuePauseS":10,"maxEpisodes":5,"escapeDistM":100}
```

Bump `version` (1–255) on every change. Collars pick it up at their next report.
Subscribe to `<TOPIC_PREFIX>/#` to see positions, events and gateway status.

## Bench mode – 3 plain ESP32 boards, no Heltec (VF_BENCH)

`VF_BENCH 1` in `vf_collar/config.h` and `vf_gateway/config.h` (the default in
this copy) runs the **same collar and gateway firmware** on plain ESP32 dev
boards, before the Heltec V4 boards arrive:

| Real system (VF_BENCH 0)        | Bench mode (VF_BENCH 1)                                   |
|---------------------------------|-----------------------------------------------------------|
| LoRa 869.525 MHz (RadioLib)     | ESP-NOW broadcast, same packets, same replies             |
| L76K GNSS                       | simulated NMEA: the cow walks a route in Parc de Milan    |
| servo on the bell latch         | on-board LED (GPIO2) = bell ringing (servo on GPIO25 optional) |
| OLED                            | nothing (read the Serial Monitor)                         |
| battery divider                 | fixed 3950 mV                                             |

Unchanged: protocol, fence maths, zone state machine, bell cue limits
(20 s on / 10 s off, 5 cues -> ESCAPED), events with ACK and retries, TDMA
slots, fence download in chunks, the duty-cycle limit (ESP-NOW reports the
real LoRa airtime).

**Setup**
1. Arduino IDE board: **ESP32 Dev Module** (all three boards). Libraries:
   TinyGPSPlus, PubSubClient, ArduinoJson 7. (RadioLib and the OLED library are
   not needed in bench mode.)
2. `vf_gateway/config.h`: your hotspot `WIFI_SSID` / `WIFI_PASS`, and a unique
   `TOPIC_PREFIX`. Upload to board 1. Turn the hotspot on first.
3. `vf_collar/config.h`: `BENCH_ROUTE 1` -> upload to board 2;
   `BENCH_ROUTE 2` -> upload to board 3.
4. Website: enter `TOPIC_PREFIX` (default `vf-alp-test-7q3/gw01`) under
   "Wi-Fi gateway topic" and press "Connect online".

The gateway also opens a small Wi-Fi network `VF-GW-2A` on the hotspot's
channel; the collars scan for it to find the channel (ESP-NOW and Wi-Fi share
one radio). Nobody needs to join it.

**Website messages** (`CLOUD_FORMAT_REBELL 1`, also usable later with LoRa):
`<prefix>/up` telemetry per report, `<prefix>/event` events + ACKs,
`<prefix>/status` gateway_position (+ health fields). The website's
"Send fence to gateway" becomes the collars' fence (downloaded at their next
report). Bells (22 Nov): `<prefix>/cmd/sound` per cow (AUTO = bell on, SILENT = bell
off, SOUND = ring now for `RING_NOW_S` = 60 s) -> new downlink `VF_MSG_MODE`,
the collar keeps its mode in flash and reports it in the uplink (`mode` byte,
uplink now 25 bytes, same LoRa airtime). `<prefix>/cmd/bells` (retained):
herd switch + daily silent hours, e.g.
`{"type":"bells","enabled":true,"schedule":{"enabled":true,"off":"20:00","on":"06:00"}}`.
The gateway keeps the plan in flash, takes the time from the internet (NTP,
`GW_TIMEZONE`), and sends `bellEnabled` to the collars in a CONFIG whenever the
result changes. Its status message reports `bells` (enabled, active, schedule,
clock). Collars pick changes up at their next report.

**Back to the real boards:** set `VF_BENCH 0` in both `config.h` files and
choose the Heltec V4 board again. Nothing else changes.

**Fix in this version (real system too):** the collar's duty-cycle limit was
1.08 s of airtime per hour instead of 108 s (`36UL` -> `3600UL`), which would
have blocked reports after ~5 per hour.

### Heltec V4 with real GPS in the ESP-NOW test (VF_RADIO_ESPNOW)

`vf_collar/config.h` now has two switches:

| VF_BENCH | VF_RADIO_ESPNOW | Collar |
|---|---|---|
| 1 | 1 | plain ESP32, simulated GPS walk, ESP-NOW (3-board test) |
| 0 | 1 | **Heltec V4 with its real L76K GPS**, OLED, ESP-NOW to the ESP32 test gateway |
| 0 | 0 | real collar: Heltec V4, LoRa |

The gateway follows VF_BENCH (ESP32 + ESP-NOW, or Heltec + LoRa).
With real GPS the cow is wherever you are: draw a fence around it on the
website (it is sent to the collar automatically). Until then the gateway's
default Parc de Milan fence applies and the collar reports "escaped".

## Change 11 Dec 2026: protections from the motor + sensor bench test (T6)

The bench test (`tests/T6_motor_sensor_bench`, the sketch used on 11 Dec) is merged into the collar:

| Bench test | Collar firmware (`vf_collar/config.h`) |
|---|---|
| ignore the cut-off for the first 500 ms | `MOTOR_INRUSH_MS 500` (was 300) |
| stop at >= 1.2 A, one reading | `MOTOR_STOP_MA 1200`, `MOTOR_STOP_SAMPLES 1` (was 3) |
| no motor without a working INA219 | `MOTOR_REQUIRE_SENSOR 1` (was: timer only); retried every loop |
| START BLOCKED if current already >= limit | checked before every move |
| SENSOR ERROR stops the motor at once | a failed read during a move stops it |
| 300 ms pause before reversing | `MOTOR_REVERSE_DELAY_MS 300` |
| I2C 100 kHz, 10 ms timeout | `ina219.h` (was 400 kHz, no timeout) |
| start peak and running peak on screen | log + screen after every move, with pack voltage |

Kept from the firmware (not in the bench test): the longest run time per move
(`MOTOR_RELEASE_MS 2000`, `MOTOR_SILENCE_MS 4000`) as a backup, and the soft start.
The INA219 range stays at ±8 A (the bench test used ±4 A): a stalled motor (~3.9 A) stays in range.

