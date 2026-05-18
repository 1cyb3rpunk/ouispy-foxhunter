# OUI-SPY FOXHUNTER

![OUI-SPY](ouispy.png)

Precision BLE proximity tracker for radio direction finding with real-time audio feedback.

> **Forked from:** [colonelpanichacks/ouispy-foxhunter](https://github.com/colonelpanichacks/ouispy-foxhunter)
> **This fork:** [1cyb3rpunk/ouispy-foxhunter](https://github.com/1cyb3rpunk/ouispy-foxhunter)

---

## What's New in This Fork

This fork contains a significant rewrite of the firmware with a focus on stability, field usability, and a fully redesigned web interface. All changes are relative to the upstream `colonelpanichacks/ouispy-foxhunter` build.

### 🐛 Bug Fixes

| # | Issue | Fix |
|---|-------|-----|
| 1 | **WiFi MAC randomization silently failed** — `esp_wifi_set_mac()` was called before the WiFi driver started | `WiFi.mode(WIFI_AP)` now called before MAC ops in `setup()`; only the AP interface MAC is set (STA not active) |
| 2 | **Race condition on RSSI across cores** — BLE callback (Core 0) wrote `currentRSSI`/`targetDetected` while `loop()` (Core 1) read them | Added `portMUX_TYPE` spinlock wrapping all shared BLE→main variable writes |
| 3 | **Web server routes re-registered on every "Stop Scanning"** — caused duplicate handlers and potential crash | `static bool serverStarted` guard — routes and `server.begin()` run exactly once |
| 4 | **BLE scan started while already running** — calling `pBLEScan->start()` without stopping first caused NimBLE assert/crash | Added stop guard in `startTrackingMode()` |
| 5 | **`checkForPanic()` was dead code** — read an NVS key that was never written anywhere | Replaced with `esp_reset_reason()` which actually reports panics and watchdog resets |
| 6 | **Deprecated LEDC API** — `ledcSetup(0,...)` / `ledcAttachPin(BUZZER_PIN, 0)` removed in ESP-IDF 5.x | Reverted to channel-based API with a `BUZZER_CHANNEL 0` define replacing all magic number `0` channel args |
| 7 | **Invalid positive RSSI capped to `-1`** — `-1 >= RSSI_ULTRA_CLOSE (-20)` would trigger solid continuous buzzer | Cap changed to `0` |
| 8 | **`WiFi.mode(WIFI_AP)` in `startConfigMode()` reset the randomized MAC** — called again after MAC was already randomized in `setup()` | Redundant `WiFi.mode()` call removed from `startConfigMode()` |
| 9 | **`softAP()` return value never checked** — silently continued if AP failed to start | Now retries once, then hard reboots if both attempts fail |
| 10 | **Blocking `delay()` calls in beep functions disconnected WiFi clients** — `ascendingBeeps()` blocked 450ms, `threeSameToneBeeps()` blocked 550ms | Replaced both with a **non-blocking millis()-based sequencer** (`tickBeepSequencer()`) |
| 11 | **BLE discovery scan crashed device** — `NimBLEDevice::deinit()` called inside BLE callback or immediately after caused panic and reboot | Deinit removed entirely; BLE stack stays initialized after discovery scan |

---

### ✨ New Features

#### BLE Device Discovery Scan
- **"📡 Scan BLE Devices" button** on the config page triggers a 5-second BLE discovery scan
- Live count updates every second during scan: *"Scanning... (8 found so far)"*
- Results populate a **dropdown sorted by signal strength** (strongest first)
- Each entry shows: `Device Name (AA:BB:CC:DD:EE:FF) [-62 dBm]` or just MAC if unnamed
- Selecting from the dropdown shows a **"🎯 Track Selected Device"** one-tap button
- Manual MAC input remains available as fallback

#### Redesigned Web Interface
- **Always-visible signal panel** at the top — 52px live RSSI reading, no button click needed
- **RSSI sparkline graph** — 30-reading history canvas showing approach/retreat trend
- **Animated signal strength bar** with colour coding (green → yellow → red)
- **Single-line MAC input** with real-time validation — auto-inserts colons as you type, border turns green/red live
- **Modal dialogs** replace `alert()`/`confirm()` — works on iOS WebViews
- **Countdown banner** after saving: *"Saved! Starting scan in 5s..."*
- **Dynamic page title** — changes to `TRACKING - OUI-SPY` during active scan
- **Auto-start status polling** on page load — if already tracking, panel shows live data immediately
- Inline styles replaced with CSS classes throughout
- `html.reserve(12288)` to reduce heap fragmentation during page generation

---

### ⚡ Performance & Stability

| Parameter | Upstream | This Fork |
|-----------|----------|-----------|
| BLE scan duty cycle (tracking) | 95% (16ms/15ms) | **87%** (70ms/60ms) — leaves room for WiFi AP |
| BLE scan duty cycle (discovery) | N/A | **62%** (50ms/40ms) |
| Post-beep blocking delay | 500ms | **100ms** (non-blocking sequencer) |
| RSSI serial print interval | 2000ms | **500ms** |
| WiFi AP startup delay | 2000ms | **500ms** |
| Dead globals removed | — | `CONFIG_TIMEOUT`, `configStartTime`, `lastConfigActivity`, `lastStatusUpdate` |
| `/status` JSON buffer | heap `String` | stack `char[320]` |

---

## Hardware

**OUI-SPY Board** — Available on [ColonelPanic.tech](https://colonelpanic.tech/)

- ESP32-S3 based tracking system
- Integrated buzzer and power management
- Ready-to-use, no additional components required

**Alternative:** Seeed Xiao ESP32-S3 with external buzzer on GPIO3

- Buzzer: GPIO3
- LED: GPIO21 (inverted logic — LOW = ON)

---

## Quick Start

1. Flash firmware via PlatformIO
2. Power on — device creates WiFi AP **`foxhunter`** (password: `foxhunting123`)
3. Connect and open `http://192.168.4.1` (or `http://foxhunter.local`)
4. Tap **📡 Scan BLE Devices** or enter a MAC manually
5. Tap **🎯 Track Selected Device** or **Save & Start Scanning**

---

## Installation

### PlatformIO

```bash
cd oui-spy-foxhunter
pio run --target upload
```

### Dependencies

- `h2zero/NimBLE-Arduino ^1.4.0`
- `mathieucarbou/ESP Async WebServer ^3.0.6`

---

## Proximity Beep Intervals

| RSSI | Distance (approx.) | Beep Interval |
|------|--------------------|---------------|
| ≥ -20 dBm | Touching | Solid continuous tone |
| -30 to -20 dBm | Within 10cm | 10–25ms |
| -40 to -30 dBm | Within 0.5m | 25–50ms |
| -55 to -40 dBm | Within 2–3m | 50–100ms |
| -65 to -55 dBm | Within 5–7m | 100–200ms |
| -75 to -65 dBm | Within 10–15m | 200–500ms |
| -85 to -75 dBm | Beyond 15m | 500ms–1s |
| < -85 dBm | Extremely far | 3s |

---

## Operation

### Tracking Mode
1. BLE scan starts with ready signal (two ascending beeps)
2. First detection: three same-tone beeps
3. Proximity feedback: variable beep interval + LED sync
4. Target lost after 5 seconds of no advertisement: buzzer silenced immediately
5. Reacquisition: silent (no beep spam)

### Serial Output
```
=== OUI-SPY FOXHUNT MODE ===
Randomized MAC:  DA:4F:9C:12:AB:3E (Stealth Mode)
✓ Access Point created successfully!
AP IP address: 192.168.4.1

✓ FOXHUNT REALTIME tracking started!
✓ TARGET ACQUIRED!
RSSI: -52 dBm | MEDIUM - Within 2-3m
RSSI: -47 dBm | STRONG - Within 0.5m
```

---

## Technical Details

- **Platform:** Seeed Xiao ESP32-S3 (ESP32-S3 @ 240MHz)
- **BLE scanning:** Continuous, 87% duty cycle during tracking
- **Coexistence:** WiFi AP + BLE share RF via ESP32 coexistence controller
- **Audio:** PWM buzzer via LEDC channel 0 @ 1kHz
- **Storage:** NVS (Preferences) — MAC, buzzer/LED settings survive reboot
- **Stealth:** WiFi MAC randomized on every boot (locally administered address)
- **Crash detection:** `esp_reset_reason()` reports panics/watchdog resets on serial at boot

---

## OUI-SPY Firmware Ecosystem

| Firmware | Description | Hardware |
|----------|-------------|----------|
| OUI-SPY Unified | Multi-mode BLE + WiFi detector | ESP32-S3 / ESP32-C5 |
| OUI-SPY Detector | Targeted BLE scanner with OUI filtering | ESP32-S3 |
| **OUI-SPY Foxhunter** | **RSSI-based proximity tracker (this project)** | **ESP32-S3** |
| Flock You | Flock Safety / Raven surveillance detection | ESP32-S3 |
| Sky-Spy | Drone Remote ID detection | ESP32-S3 / ESP32-C5 |
| Remote-ID-Spoofer | WiFi Remote ID spoofer & simulator with swarm mode | ESP32-S3 |
| OUI-SPY UniPwn | Unitree robot exploitation system | ESP32-S3 |

---

## License

Open source project. Modifications welcome.
