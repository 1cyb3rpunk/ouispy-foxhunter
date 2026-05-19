#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include <NimBLEScan.h>
#include <NimBLEAdvertisedDevice.h>
#include <esp_wifi.h>
#include <esp_random.h>
#include <esp_system.h>
#include <ESPmDNS.h>

// Hardware configuration
#define BUZZER_PIN 3
#define BUZZER_CHANNEL 0
#define BUZZER_DUTY 127
#define LED_PIN 21

// Network configuration
const char* AP_SSID = "foxhunter";
const char* AP_PASSWORD = "foxhunting123";

// Timing constants (for better maintainability)
const unsigned long TARGET_LOST_TIMEOUT = 5000;  // 5 seconds
const unsigned long RSSI_PRINT_INTERVAL = 500;   // 500ms - responsive for foxhunting
const unsigned long STATUS_UPDATE_INTERVAL = 500; // 500ms for live status
const int BEEP_DURATION_MS = 50;

// Proximity range thresholds (adjusted for real-world BLE performance)
// Note: RSSI values closer to 0 = stronger signal
const int RSSI_ULTRA_CLOSE = -20;      // Physical contact / touching (solid beep)
const int RSSI_VERY_STRONG = -30;      // Within 10cm - extremely close
const int RSSI_STRONG = -40;           // Within 0.5m - very close
const int RSSI_MEDIUM = -55;           // Within 2-3m - medium range
const int RSSI_WEAK = -65;             // Within 5-7m - far
const int RSSI_VERY_WEAK = -75;        // Within 10-15m - very far
const int RSSI_EXTREMELY_WEAK = -85;   // Beyond 15m - extremely far

// Operating modes (using enum class for type safety)
enum class OperatingMode : uint8_t {
    CONFIG,
    TRACKING
};

// Target types
enum class TargetType : uint8_t {
    BLE,
    WIFI_AP,      // WiFi Access Point (network)
    WIFI_STATION  // WiFi Station (client device)
};

// Global variables
OperatingMode currentMode = OperatingMode::CONFIG;
AsyncWebServer server(80);
Preferences preferences;
NimBLEScan* pBLEScan;

String targetMAC = "";
TargetType targetType = TargetType::BLE; // Default to BLE
unsigned long modeSwitchScheduled = 0;
unsigned long deviceResetScheduled = 0;
volatile bool targetDetected = false;
volatile int currentRSSI = -100;
volatile unsigned long lastTargetSeen = 0;
bool firstDetection = true;
bool sessionFirstDetection = true; // Only beep once per hunting session

// Persistent settings
bool buzzerEnabled = true;
bool ledEnabled = true;

// Simple beep state
bool isBeeping = false;
unsigned long lastBeepStart = 0;

// Serial output synchronization - avoid concurrent writes
volatile bool newTargetDetected = false;

// Live status tracking
String lastProximityLevel = "Unknown";

// Track WiFi client connections
static uint8_t lastClientCount = 0;

// BLE callback thread-safety (BLE runs on Core 0, loop() on Core 1)
static portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;

// BLE discovery scan (config mode)
#define MAX_SCAN_RESULTS 30
struct ScanResult {
    char mac[18];
    char name[32];
    int rssi;
    uint8_t type; // 0=BLE, 1=WiFi AP, 2=WiFi Station
    uint8_t channel; // WiFi channel (if applicable)
};
static ScanResult scanResults[MAX_SCAN_RESULTS];
static int         scanResultCount  = 0;
static volatile bool scanInProgress = false;
static volatile bool scanComplete   = false;

// WiFi scanning variables
static volatile bool wifiScanInProgress = false;
static volatile bool wifiStationScanActive = false;

// WiFi station detection (promiscuous mode)
struct WiFiStationInfo {
    uint8_t mac[6];
    uint8_t bssid[6]; // AP MAC this station is connected to
    int8_t rssi;
    uint8_t channel;
    unsigned long lastSeen;
};
#define MAX_WIFI_STATIONS 50
static WiFiStationInfo wifiStations[MAX_WIFI_STATIONS];
static int wifiStationCount = 0;
static portMUX_TYPE wifiMux = portMUX_INITIALIZER_UNLOCKED;

// WiFi promiscuous mode callback for station detection
void IRAM_ATTR wifiPromiscuousCallback(void* buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_MGMT && type != WIFI_PKT_DATA) return;

    wifi_promiscuous_pkt_t *pkt = (wifi_promiscuous_pkt_t*)buf;
    wifi_pkt_rx_ctrl_t *ctrl = &pkt->rx_ctrl;
    uint8_t *payload = pkt->payload;

    // IEEE 802.11 frame structure:
    // Bytes 0-1: Frame Control
    // Bytes 2-3: Duration
    // Bytes 4-9: Address 1 (Receiver/Destination)
    // Bytes 10-15: Address 2 (Transmitter/Source)
    // Bytes 16-21: Address 3 (BSSID or additional address)

    uint8_t *addr1 = &payload[4];  // Receiver
    uint8_t *addr2 = &payload[10]; // Transmitter (Source)
    uint8_t *addr3 = &payload[16]; // BSSID or routing

    uint8_t frameType = payload[0] & 0x0C;
    uint8_t frameSubtype = (payload[0] & 0xF0) >> 4;

    uint8_t *stationMAC = nullptr;
    uint8_t *apBSSID = nullptr;

    // Determine station and BSSID based on frame type
    if (type == WIFI_PKT_DATA) {
        // Data frames: check ToDS and FromDS bits
        uint8_t toDS = (payload[1] & 0x01);
        uint8_t fromDS = (payload[1] & 0x02) >> 1;

        if (toDS && !fromDS) {
            // Station to AP: addr1=BSSID, addr2=station, addr3=destination
            stationMAC = addr2;
            apBSSID = addr1;
        } else if (!toDS && fromDS) {
            // AP to Station: addr1=station, addr2=BSSID, addr3=source
            stationMAC = addr1;
            apBSSID = addr2;
        }
    } else if (type == WIFI_PKT_MGMT) {
        // Management frames: addr3 is typically BSSID
        apBSSID = addr3;

        // Probe requests: station is transmitter
        if (frameSubtype == 4) { // Probe Request
            stationMAC = addr2;
            apBSSID = addr1; // May be broadcast
        }
        // Association/Reassociation: addr1=AP, addr2=station
        else if (frameSubtype == 0 || frameSubtype == 2) { // Assoc/Reassoc Request
            stationMAC = addr2;
            apBSSID = addr1;
        }
    }

    if (!stationMAC || !apBSSID) return;

    // Ignore broadcast/multicast stations
    if (stationMAC[0] & 0x01) return;

    int8_t rssi = ctrl->rssi;
    if (rssi == 0 || rssi < -100) return;

    // Update or add station with BSSID association
    taskENTER_CRITICAL(&wifiMux);
    bool found = false;
    for (int i = 0; i < wifiStationCount; i++) {
        if (memcmp(wifiStations[i].mac, stationMAC, 6) == 0) {
            wifiStations[i].rssi = rssi;
            wifiStations[i].lastSeen = millis();
            // Update BSSID if not broadcast
            if (!(apBSSID[0] == 0xFF && apBSSID[1] == 0xFF)) {
                memcpy(wifiStations[i].bssid, apBSSID, 6);
            }
            wifiStations[i].channel = ctrl->channel;
            found = true;
            break;
        }
    }

    if (!found && wifiStationCount < MAX_WIFI_STATIONS) {
        memcpy(wifiStations[wifiStationCount].mac, stationMAC, 6);
        memcpy(wifiStations[wifiStationCount].bssid, apBSSID, 6);
        wifiStations[wifiStationCount].rssi = rssi;
        wifiStations[wifiStationCount].channel = ctrl->channel;
        wifiStations[wifiStationCount].lastSeen = millis();
        wifiStationCount++;
    }
    taskEXIT_CRITICAL(&wifiMux);
}

// WiFi network scanning functions
void startWiFiNetworkScan() {
    WiFi.mode(WIFI_AP_STA); // Enable both AP and STA for scanning
    WiFi.scanDelete();
    wifiScanInProgress = true;
    WiFi.scanNetworks(true, false, false, 300); // Async scan, show hidden, passive, 300ms per channel
    Serial.println("[WIFI SCAN] Network scan started");
}

void addWiFiScanResultsToList() {
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING || n == WIFI_SCAN_FAILED) return;

    for (int i = 0; i < n && scanResultCount < MAX_SCAN_RESULTS; i++) {
        String bssid = WiFi.BSSIDstr(i);
        bssid.toUpperCase();

        // Deduplicate
        bool exists = false;
        for (int j = 0; j < scanResultCount; j++) {
            if (String(scanResults[j].mac) == bssid) {
                exists = true;
                break;
            }
        }

        if (!exists) {
            ScanResult& r = scanResults[scanResultCount];
            bssid.toCharArray(r.mac, sizeof(r.mac));
            String ssid = WiFi.SSID(i);
            if (ssid.length() > 0) {
                ssid.toCharArray(r.name, sizeof(r.name));
            } else {
                snprintf(r.name, sizeof(r.name), "[Hidden Network]");
            }
            r.rssi = WiFi.RSSI(i);
            r.type = 1; // WiFi AP
            r.channel = WiFi.channel(i);
            scanResultCount++;
        }
    }

    WiFi.scanDelete();
    wifiScanInProgress = false;
    Serial.printf("[WIFI SCAN] Added %d WiFi networks\n", n);
}

void startWiFiStationScan() {
    wifiStationCount = 0;
    wifiStationScanActive = true;

    // Set promiscuous mode callback
    wifi_promiscuous_filter_t filter;
    filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;

    esp_wifi_set_promiscuous_rx_cb(wifiPromiscuousCallback);
    esp_wifi_set_promiscuous_filter(&filter);
    esp_wifi_set_promiscuous(true);

    Serial.println("[WIFI SCAN] Station detection started (promiscuous mode)");
}

void stopWiFiStationScan() {
    esp_wifi_set_promiscuous(false);
    wifiStationScanActive = false;

    // Add detected stations to scan results
    taskENTER_CRITICAL(&wifiMux);
    for (int i = 0; i < wifiStationCount && scanResultCount < MAX_SCAN_RESULTS; i++) {
        ScanResult& r = scanResults[scanResultCount];
        snprintf(r.mac, sizeof(r.mac), "%02X:%02X:%02X:%02X:%02X:%02X",
                 wifiStations[i].mac[0], wifiStations[i].mac[1], wifiStations[i].mac[2],
                 wifiStations[i].mac[3], wifiStations[i].mac[4], wifiStations[i].mac[5]);
        snprintf(r.name, sizeof(r.name), "[WiFi Station]");
        r.rssi = wifiStations[i].rssi;
        r.type = 2; // WiFi Station
        r.channel = 0;
        scanResultCount++;
    }
    taskEXIT_CRITICAL(&wifiMux);

    Serial.printf("[WIFI SCAN] Station detection complete - found %d stations\n", wifiStationCount);
}

// Error logging functions
void logErrorToNVS(const char* errorType, const char* errorMsg) {
    preferences.begin("errors", false);
    int errorCount = preferences.getInt("errorCount", 0);

    // Ring buffer: overwrite oldest slot, preserve all 10 most recent errors
    int slotIndex = errorCount % 10;
    String errorKey = "err" + String(slotIndex);
    String errorData = String(millis()) + "|" + String(errorType) + "|" + String(errorMsg);
    preferences.putString(errorKey.c_str(), errorData);
    preferences.putInt("errorCount", errorCount + 1);
    preferences.end();

    Serial.printf("[ERROR LOG] %s: %s\n", errorType, errorMsg);
}

void printErrorLog() {
    preferences.begin("errors", true);
    int errorCount = preferences.getInt("errorCount", 0);

    if (errorCount > 0) {
        Serial.println("\n=== ERROR LOG (Last " + String(errorCount) + " errors) ===");
        for (int i = 0; i < errorCount && i < 10; i++) {
            String errorKey = "err" + String(i);
            String errorData = preferences.getString(errorKey.c_str(), "");
            if (errorData.length() > 0) {
                Serial.println(errorData);
            }
        }
        Serial.println("=====================================\n");
    }
    preferences.end();
}

void clearErrorLog() {
    preferences.begin("errors", false);
    preferences.clear();
    preferences.end();
    Serial.println("[ERROR LOG] Cleared");
}

void checkForPanic() {
    esp_reset_reason_t reason = esp_reset_reason();
    if (reason == ESP_RST_PANIC || reason == ESP_RST_INT_WDT ||
        reason == ESP_RST_TASK_WDT || reason == ESP_RST_WDT) {
        const char* reasonStr = (reason == ESP_RST_PANIC)    ? "Software panic/exception" :
                                (reason == ESP_RST_INT_WDT)  ? "Interrupt watchdog" :
                                (reason == ESP_RST_TASK_WDT) ? "Task watchdog" : "Watchdog";
        Serial.printf("\n!!! RECOVERED FROM CRASH: %s (code %d) !!!\n", reasonStr, (int)reason);
        Serial.println("Check serial output above for stack trace details.");
    }
}

int calculateBeepInterval(int rssi) {
    // REAL-TIME foxhunting intervals with named constants
    // RSSI ranges: -95 (very weak) to -30 (very strong)
    if (rssi >= RSSI_VERY_STRONG) {
        return map(rssi, RSSI_VERY_STRONG, RSSI_ULTRA_CLOSE, 25, 10); // 25ms to 10ms - INSANE SPEED
    } else if (rssi >= RSSI_STRONG) {
        return map(rssi, RSSI_STRONG, RSSI_VERY_STRONG, 50, 25); // 50ms to 25ms - VERY FAST
    } else if (rssi >= RSSI_MEDIUM) {
        return map(rssi, RSSI_MEDIUM, RSSI_STRONG, 100, 50); // 100ms to 50ms - FAST
    } else if (rssi >= RSSI_WEAK) {
        return map(rssi, RSSI_WEAK, RSSI_MEDIUM, 200, 100); // 200ms to 100ms - MEDIUM
    } else if (rssi >= RSSI_VERY_WEAK) {
        return map(rssi, RSSI_VERY_WEAK, RSSI_WEAK, 500, 200); // 500ms to 200ms - SLOW
    } else if (rssi >= RSSI_EXTREMELY_WEAK) {
        return map(rssi, RSSI_EXTREMELY_WEAK, RSSI_VERY_WEAK, 1000, 500); // 1000ms to 500ms - VERY SLOW
    } else {
        return 3000; // 3000ms max for very weak signals
    }
}

// Get proximity level description for live status
String getProximityLevel(int rssi) {
    if (rssi >= RSSI_ULTRA_CLOSE) {
        return "ULTRA CLOSE - TOUCHING!";
    } else if (rssi >= RSSI_VERY_STRONG) {
        return "VERY STRONG - Within 10cm";
    } else if (rssi >= RSSI_STRONG) {
        return "STRONG - Within 0.5m";
    } else if (rssi >= RSSI_MEDIUM) {
        return "MEDIUM - Within 2-3m";
    } else if (rssi >= RSSI_WEAK) {
        return "WEAK - Within 5-7m";
    } else if (rssi >= RSSI_VERY_WEAK) {
        return "VERY WEAK - Within 10-15m";
    } else {
        return "EXTREMELY WEAK - Beyond 15m";
    }
}

// LED control functions (inverted logic for Xiao ESP32-S3)
void ledOn() {
    if (ledEnabled) {
        digitalWrite(LED_PIN, LOW);  // LOW = LED ON for Xiao ESP32-S3
    }
}

void ledOff() {
    if (ledEnabled) {
        digitalWrite(LED_PIN, HIGH); // HIGH = LED OFF for Xiao ESP32-S3
    }
}

// Buzzer functions
void singleBeep() {
    if (buzzerEnabled) {
        ledcWrite(BUZZER_CHANNEL, BUZZER_DUTY);
    }
    ledOn();
    delay(100);
    ledcWrite(BUZZER_CHANNEL, 0);
    ledOff();
}

// ---------------------------------------------------------------------------
// Non-blocking beep sequencer
// Replaces blocking delay()-based ascendingBeeps / threeSameToneBeeps
// ---------------------------------------------------------------------------
struct BeepStep { uint16_t freq; uint16_t onMs; uint16_t offMs; };

// Sequences (terminated by a {0,0,0} entry)
static const BeepStep SEQ_ASCENDING[]  = {{1900,150,50},{2200,150,100},{0,0,0}};
static const BeepStep SEQ_DETECTION[]  = {{1000,100,50},{1000,100,50},{1000,100,100},{0,0,0}};

static const BeepStep* seqCurrent = nullptr;
static int             seqStep    = 0;
static bool            seqInTone  = false;
static unsigned long   seqNextMs  = 0;

void startBeepSequence(const BeepStep* seq) {
    seqCurrent = seq;
    seqStep    = 0;
    seqInTone  = false;
    seqNextMs  = millis();
}

bool isSequencePlaying() { return seqCurrent != nullptr; }

void tickBeepSequencer() {
    if (!seqCurrent) return;
    if (millis() < seqNextMs) return;

    const BeepStep& s = seqCurrent[seqStep];
    if (s.onMs == 0) {                   // terminator reached
        seqCurrent = nullptr;
        ledcWriteTone(BUZZER_CHANNEL, 1000);
        ledcWrite(BUZZER_CHANNEL, 0);
        ledOff();
        return;
    }

    if (!seqInTone) {
        if (buzzerEnabled) {
            ledcWriteTone(BUZZER_CHANNEL, s.freq);
            ledcWrite(BUZZER_CHANNEL, BUZZER_DUTY);
        }
        ledOn();
        seqInTone = true;
        seqNextMs = millis() + s.onMs;
    } else {
        ledcWrite(BUZZER_CHANNEL, 0);
        ledOff();
        seqInTone = false;
        seqNextMs = millis() + s.offMs;
        seqStep++;
    }
}

// Handle proximity beeping based on RSSI
void handleProximityBeeping() {
    unsigned long currentTime = millis();
    int beepInterval = calculateBeepInterval(currentRSSI);

    // Ultra close - solid beep (continuous)
    if (currentRSSI >= RSSI_ULTRA_CLOSE) {
        if (buzzerEnabled) {
            ledcWriteTone(BUZZER_CHANNEL, 1000);
            ledcWrite(BUZZER_CHANNEL, BUZZER_DUTY);
        }
        ledOn();
        isBeeping = true;
        return;
    }

    // Regular proximity beeping with aggressive timing
    if (isBeeping) {
        // Check if beep duration is over
        if (currentTime - lastBeepStart >= BEEP_DURATION_MS) {
            // Turn off beep
            ledcWrite(BUZZER_CHANNEL, 0);
            ledOff();
            isBeeping = false;
        }
    } else {
        // Check if it's time for next beep
        if (currentTime - lastBeepStart >= beepInterval) {
            // Start new beep
            if (buzzerEnabled) {
                ledcWriteTone(BUZZER_CHANNEL, 1000);
                ledcWrite(BUZZER_CHANNEL, BUZZER_DUTY);
            }
            ledOn();
            isBeeping = true;
            lastBeepStart = currentTime;
        }
    }
}

// BLE discovery callback (config-mode scan)
class DiscoveryCallbacks : public NimBLEAdvertisedDeviceCallbacks {
    void onResult(NimBLEAdvertisedDevice* d) override {
        if (!d || scanResultCount >= MAX_SCAN_RESULTS) return;
        String mac = d->getAddress().toString().c_str();
        mac.toUpperCase();
        // Deduplicate
        for (int i = 0; i < scanResultCount; i++) {
            if (String(scanResults[i].mac) == mac) {
                scanResults[i].rssi = d->getRSSI(); // update RSSI
                return;
            }
        }
        ScanResult& r = scanResults[scanResultCount];
        mac.toCharArray(r.mac, sizeof(r.mac));
        if (d->haveName()) {
            String n = d->getName().c_str();
            n.toCharArray(r.name, sizeof(r.name));
        } else {
            r.name[0] = '\0';
        }
        r.rssi = d->getRSSI();
        r.type = 0; // BLE device
        r.channel = 0;
        scanResultCount++;
    }
};
static DiscoveryCallbacks discoveryCallbacks;

// Validate MAC address format: XX:XX:XX:XX:XX:XX
bool isValidMAC(const String& mac) {
    if (mac.length() != 17) return false;
    for (int i = 0; i < 17; i++) {
        if (i % 3 == 2) {
            if (mac[i] != ':') return false;
        } else {
            if (!isxdigit((unsigned char)mac[i])) return false;
        }
    }
    return true;
}

// Configuration storage
void saveConfiguration() {
    preferences.begin("tracker", false);
    preferences.putString("targetMAC", targetMAC);
    preferences.putUChar("targetType", (uint8_t)targetType);
    preferences.putBool("buzzerEnabled", buzzerEnabled);
    preferences.putBool("ledEnabled", ledEnabled);
    preferences.end();
    Serial.println("Configuration saved to NVS");
}

// Load configuration from NVS
void loadConfiguration() {
    preferences.begin("tracker", true);
    targetMAC = preferences.getString("targetMAC", "");
    targetType = (TargetType)preferences.getUChar("targetType", 0); // Default to BLE
    buzzerEnabled = preferences.getBool("buzzerEnabled", true);
    ledEnabled = preferences.getBool("ledEnabled", true);
    preferences.end();

    if (targetMAC.length() > 0) {
        targetMAC.toUpperCase(); // Ensure consistent case for comparison
        Serial.println("Configuration loaded from NVS");
        Serial.println("Target MAC: " + targetMAC);
        Serial.print("Target Type: ");
        Serial.println(targetType == TargetType::BLE ? "BLE" :
                      targetType == TargetType::WIFI_AP ? "WiFi Network" : "WiFi Station");
    }
    Serial.println("Buzzer enabled: " + String(buzzerEnabled ? "Yes" : "No"));
    Serial.println("LED enabled: " + String(ledEnabled ? "Yes" : "No"));
}

// HTML generation helper functions
String generateHTMLHeader() {
    return R"html(<!DOCTYPE html><html lang="en"><head><meta charset="UTF-8"><title>OUI-SPY FOXHUNT</title><meta name="viewport" content="width=device-width,initial-scale=1">)html";
}

// CSS styles for the web interface
String generateHTMLStyles() {
    return R"html(<style>
*{box-sizing:border-box}
body{font-family:'Segoe UI',Tahoma,Geneva,Verdana,sans-serif;margin:0;padding:20px;transition:background .3s,color .3s;overflow-x:hidden}
body.dark-theme{background:#0f0f23;color:#fff}
body.light-theme{background:#f5f5f5;color:#1a1a1a}
.container{max-width:700px;margin:0 auto;padding:40px;border-radius:16px;box-shadow:0 8px 32px rgba(0,0,0,.2)}
.dark-theme .container{background:rgba(255,255,255,.02);backdrop-filter:blur(5px);border:1px solid rgba(255,255,255,.05)}
.light-theme .container{background:#fff;border:1px solid rgba(0,0,0,.1)}
h1{text-align:center;margin:0 0 20px;font-size:48px;font-weight:700;background:linear-gradient(45deg,#8a2be2,#4169e1);-webkit-background-clip:text;background-clip:text;-webkit-text-fill-color:transparent;letter-spacing:3px}
@media(max-width:768px){h1{font-size:clamp(28px,8vw,48px)}.container{padding:20px;margin:10px}}
.section{margin-bottom:22px;padding:20px;border-radius:12px}
.dark-theme .section{border:1px solid rgba(255,255,255,.1);background:rgba(255,255,255,.01)}
.light-theme .section{border:1px solid rgba(0,0,0,.1);background:rgba(0,0,0,.02)}
.section h3{margin:0 0 14px;font-size:17px;font-weight:600}
.mac-input{width:100%;padding:14px;border-radius:8px;font-family:'Courier New',monospace;font-size:16px;letter-spacing:2px;transition:border-color .2s,box-shadow .2s}
.dark-theme .mac-input{border:2px solid rgba(255,255,255,.2);background:rgba(255,255,255,.04);color:#fff}
.light-theme .mac-input{border:2px solid rgba(0,0,0,.2);background:#fff;color:#1a1a1a}
.mac-input:focus{outline:0}
.mac-input.valid{border-color:#00c853!important;box-shadow:0 0 0 3px rgba(0,200,83,.2)}
.mac-input.invalid{border-color:#ff4444!important;box-shadow:0 0 0 3px rgba(255,68,68,.2)}
.mac-hint{font-size:12px;margin-top:6px;min-height:18px}
.mac-hint.ok{color:#00c853}.mac-hint.err{color:#ff4444}.mac-hint.neutral{color:#a0a0a0}
.toggle-container{display:flex;flex-direction:column;gap:12px}
.toggle-item{display:flex;align-items:center;gap:12px;padding:12px;border-radius:8px}
.dark-theme .toggle-item{border:1px solid rgba(255,255,255,.1);background:rgba(255,255,255,.02)}
.light-theme .toggle-item{border:1px solid rgba(0,0,0,.1);background:rgba(0,0,0,.02)}
.toggle-item input[type=checkbox]{width:20px;height:20px;accent-color:#4ecdc4;cursor:pointer}
.toggle-label{font-weight:500;cursor:pointer;user-select:none}
.toggle-desc{font-size:12px;color:#a0a0a0;margin-left:auto}
.signal-panel{margin-bottom:22px;padding:20px;border-radius:12px;border:2px solid rgba(0,255,100,.25);background:rgba(0,30,15,.5)}
.light-theme .signal-panel{background:rgba(0,100,50,.06);border-color:rgba(0,150,80,.3)}
.signal-panel h3{margin:0 0 14px;color:#00ff64;font-size:17px;font-weight:600;text-align:center}
.rssi-big{font-size:52px;font-weight:700;text-align:center;letter-spacing:2px;line-height:1;margin:6px 0;transition:color .3s}
.proximity-label{text-align:center;font-size:15px;font-weight:600;margin:6px 0 12px;min-height:20px;transition:color .3s}
.signal-bar-wrap{height:13px;background:rgba(255,255,255,.08);border-radius:7px;overflow:hidden;margin:0 0 12px}
.signal-bar-fill{height:100%;width:0%;border-radius:7px;transition:width .4s ease,background .4s ease}
.sparkline-wrap{margin:8px 0 4px}
.sparkline-wrap canvas{width:100%;height:55px;display:block;border-radius:6px}
.spark-label{font-size:11px;color:#505070;text-align:center;margin-bottom:8px}
.det-row{display:flex;justify-content:space-between;align-items:center;margin-top:8px;padding:9px 12px;border-radius:7px;background:rgba(0,0,0,.2)}
.det-row .lbl{font-size:12px;color:#a0a0a0}
.det-row .val{font-size:14px;font-weight:600}
.button-container{text-align:center;margin-top:28px;padding-top:22px}
.dark-theme .button-container{border-top:1px solid #333}
.light-theme .button-container{border-top:1px solid #ddd}
.btn{color:#fff;padding:12px 20px;border:none;border-radius:8px;cursor:pointer;font-size:15px;font-weight:500;margin:5px 4px;transition:all .25s}
.btn:hover{transform:translateY(-2px);filter:brightness(1.15)}
.btn:active{transform:translateY(0)}
.btn-save{background:linear-gradient(135deg,#00c853,#64dd17);font-size:16px;padding:14px 26px}
.btn-stop{background:linear-gradient(135deg,#ff6b00,#ff8c00)}
.btn-theme{background:linear-gradient(135deg,#8a2be2,#4169e1)}
.btn-clear{background:#8b0000}
.btn-reset{background:#4a0000}
.btn-sm{padding:8px 18px;font-size:14px}
.countdown{display:none;position:fixed;top:0;left:0;right:0;z-index:100;background:linear-gradient(135deg,#00c853,#64dd17);color:#000;text-align:center;padding:13px;font-size:16px;font-weight:700}
.modal-overlay{display:none;position:fixed;inset:0;background:rgba(0,0,0,.72);z-index:200;align-items:center;justify-content:center}
.modal-overlay.show{display:flex}
.modal-box{background:#1a1a2e;border:1px solid rgba(255,255,255,.15);border-radius:14px;padding:28px;max-width:340px;width:90%;text-align:center}
.light-theme .modal-box{background:#fff;border-color:rgba(0,0,0,.15)}
.modal-box p{margin:0 0 18px;font-size:15px;line-height:1.5}
.modal-btns{display:flex;gap:10px;justify-content:center}
.info-banner{padding:12px 15px;border-radius:8px;margin-bottom:20px;font-size:13px;line-height:1.5}
.dark-theme .info-banner{background:rgba(255,20,147,.05);border:1px solid rgba(255,20,147,.2)}
.light-theme .info-banner{background:rgba(255,20,147,.1);border:1px solid rgba(255,20,147,.3)}
.scan-row{display:flex;gap:8px;margin-bottom:10px;align-items:center}
.btn-scan{background:linear-gradient(135deg,#0066cc,#0099ff);flex-shrink:0}
.scan-status{font-size:12px;color:#a0a0a0;min-height:16px;margin-bottom:6px}
.scan-select{width:100%;padding:12px;border-radius:8px;font-family:'Courier New',monospace;font-size:14px;cursor:pointer;display:none}
.dark-theme .scan-select{background:#1a1a2e;color:#fff;border:2px solid rgba(255,255,255,.2)}
.light-theme .scan-select{background:#fff;color:#1a1a1a;border:2px solid rgba(0,0,0,.2)}
.scan-select:focus{outline:0;border-color:#4ecdc4}
.or-divider{text-align:center;font-size:12px;color:#555;margin:8px 0}
</style>)html";
}

// Generate always-visible signal panel
String generateSignalPanel() {
    return R"html(<div class="signal-panel"><h3>&#x1F4F6; Signal Strength</h3>
<div class="rssi-big" id="statusRSSI" style="color:#555">-- dBm</div>
<div class="proximity-label" id="statusProximity" style="color:#666">Searching...</div>
<div class="signal-bar-wrap"><div class="signal-bar-fill" id="signalFill"></div></div>
<div class="sparkline-wrap"><canvas id="sparkline" height="55"></canvas>
<div class="spark-label">RSSI history (last 30 readings)</div></div>
<div class="det-row"><span class="lbl">Target MAC</span>
<span class="val" id="statusTargetMAC" style="font-family:'Courier New',monospace;color:#4ecdc4">--</span></div>
<div class="det-row"><span class="lbl">Detection</span>
<span class="val" id="statusDetection" style="color:#666">Not detected</span></div>
<div class="det-row"><span class="lbl">Mode</span>
<span class="val" id="statusMode" style="color:#ffd93d">CONFIG</span></div>
</div>)html";
}

// Generate MAC input section (single-line with live validation + unified scan dropdown)
String generateMACInputSection(const String& placeholder) {
    String html = R"html(<div class="section"><h3>Target MAC Address</h3>
<input class="mac-input" id="macInput" name="targetMAC" type="text" maxlength="17"
  autocomplete="off" autocorrect="off" spellcheck="false" placeholder=")html";
    html += placeholder;
    html += R"html(" value=")html";
    html += targetMAC;
    html += R"html("><div class="mac-hint neutral" id="macHint">Format: XX:XX:XX:XX:XX:XX</div>
<input type="hidden" id="targetType" name="targetType" value="0">
</div>)html";
    return html;
}

// Generate settings toggles
String generateSettingsToggles() {
    String html = R"html(<div class="section"><h3>Audio &amp; Visual Settings</h3><div class="toggle-container">
<div class="toggle-item"><input type="checkbox" id="buzzerEnabled" name="buzzerEnabled" )html";
    html += buzzerEnabled ? "checked" : "";
    html += R"html(><label class="toggle-label" for="buzzerEnabled">Enable Buzzer</label>
<span class="toggle-desc">Proximity beeps</span></div>
<div class="toggle-item"><input type="checkbox" id="ledEnabled" name="ledEnabled" )html";
    html += ledEnabled ? "checked" : "";
    html += R"html(><label class="toggle-label" for="ledEnabled">Enable LED</label>
<span class="toggle-desc">Blinks with buzzer</span></div>
</div></div>)html";
    return html;
}

// Generate action buttons
String generateButtons() {
    return R"html(<div class="button-container">
<button type="submit" class="btn btn-save">&#x1F3AF; Save &amp; Start Scanning</button>
<button type="button" class="btn btn-stop" onclick="doStop()">&#x23F9; Stop Scanning</button>
<button type="button" class="btn btn-theme" onclick="toggleTheme()">&#x1F319; Theme</button>
<button type="button" class="btn btn-clear" onclick="doClear()">&#x1F5D1; Clear Config</button>
<button type="button" class="btn btn-reset" onclick="doReset()">&#x26A0; Device Reset</button>
</div>)html";
}

// Generate modal + countdown banner
String generateModal() {
    return R"html(<div class="modal-overlay" id="modal">
<div class="modal-box"><p id="modalMsg"></p>
<div class="modal-btns">
<button type="button" class="btn btn-save btn-sm" id="modalOk">OK</button>
<button type="button" class="btn btn-sm" style="background:#555" id="modalCancel">Cancel</button>
</div></div></div>
<div class="countdown" id="countdown"></div>)html";
}

// Generate JavaScript
String generateJavaScript() {
    return R"html(<script>
// Theme
function toggleTheme(){const b=document.body,d=b.classList.contains('dark-theme');b.classList.toggle('dark-theme',!d);b.classList.toggle('light-theme',d);localStorage.setItem('theme',d?'light':'dark')}
// Modal (replaces alert/confirm)
function showAlert(msg,cb){_modal(msg,cb,false)}
function showConfirm(msg,cb){_modal(msg,cb,true)}
function _modal(msg,cb,cancel){
  document.getElementById('modalMsg').innerHTML=msg;
  var m=document.getElementById('modal');
  m.classList.add('show');
  var cn=document.getElementById('modalCancel');
  cn.style.display=cancel?'':'none';
  document.getElementById('modalOk').onclick=function(){m.classList.remove('show');if(cb)cb()};
  cn.onclick=function(){m.classList.remove('show')};
}
// MAC input: auto-insert colons, live validation
function initMAC(){
  var inp=document.getElementById('macInput');
  if(!inp)return;
  function fmt(){
    var raw=inp.value.replace(/[^0-9a-fA-F]/g,'').slice(0,12);
    var out='';
    for(var i=0;i<raw.length;i++){if(i&&i%2===0)out+=':';out+=raw[i];}
    inp.value=out;
    validate();
  }
  inp.addEventListener('input',fmt);
  validate();
}
function validate(){
  var inp=document.getElementById('macInput');
  var hint=document.getElementById('macHint');
  var v=inp.value;
  var ok=/^([0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}$/i.test(v);
  var empty=!v.length;
  inp.classList.toggle('valid',ok);
  inp.classList.toggle('invalid',!ok&&!empty);
  if(ok){hint.textContent='Valid MAC address';hint.className='mac-hint ok';}
  else if(empty){hint.textContent='Format: XX:XX:XX:XX:XX:XX';hint.className='mac-hint neutral';}
  else{hint.textContent='Need 6 hex pairs with colons (e.g. AB:CD:EF:12:34:56)';hint.className='mac-hint err';}
  return ok;
}
// Sparkline
var _hist=[];
function drawSparkline(rssi){
  _hist.push(rssi);
  if(_hist.length>30)_hist.shift();
  var c=document.getElementById('sparkline');
  if(!c||_hist.length<2)return;
  c.width=c.offsetWidth||300;
  var ctx=c.getContext('2d'),w=c.width,h=c.height;
  ctx.clearRect(0,0,w,h);
  var g=ctx.createLinearGradient(0,0,w,0);
  g.addColorStop(0,'rgba(0,200,83,.5)');g.addColorStop(1,'#00ff64');
  ctx.strokeStyle=g;ctx.lineWidth=2;ctx.lineJoin='round';
  ctx.beginPath();
  _hist.forEach(function(v,i){
    var x=(i/(_hist.length-1))*w,y=h-((v+100)/100)*h;
    i?ctx.lineTo(x,y):ctx.moveTo(x,y);
  });
  ctx.stroke();
  ctx.lineTo(w,h);ctx.lineTo(0,h);ctx.closePath();
  ctx.fillStyle='rgba(0,200,83,.07)';ctx.fill();
}
// Signal bar
function updateBar(rssi,det){
  var f=document.getElementById('signalFill');
  if(!f)return;
  if(!det||rssi===-100){f.style.width='0%';f.style.background='#333';return;}
  var pct=Math.max(0,Math.min(100,(rssi+100)));
  f.style.width=pct+'%';
  f.style.background=rssi>=-35?'#00c853':rssi>=-55?'#ffd93d':rssi>=-75?'#ff6b6b':'#ff3333';
}
// Status polling
var _poll=null;
function startPolling(){updateStatus();if(_poll)clearInterval(_poll);_poll=setInterval(updateStatus,1000);}
function updateStatus(){
  fetch('/status').then(function(r){return r.json();}).then(function(d){
    var trk=d.mode==='TRACKING';
    document.title=trk?'TRACKING - OUI-SPY':'OUI-SPY FOXHUNT';
    var me=document.getElementById('statusMode');
    if(me){me.textContent=trk?'TRACKING':'CONFIG';me.style.color=trk?'#00ff64':'#ffd93d';}
    var tm=document.getElementById('statusTargetMAC');
    if(tm)tm.textContent=d.targetMAC||'--';
    var det=d.targetDetected&&d.rssi!==-100;
    var re=document.getElementById('statusRSSI');
    if(re){
      if(det){
        re.textContent=d.rssi+' dBm';
        re.style.color=d.rssi>=-35?'#00ff00':d.rssi>=-55?'#ffd93d':d.rssi>=-75?'#ff6b6b':'#ff3333';
        drawSparkline(d.rssi);
      } else {re.textContent='-- dBm';re.style.color='#555';}
    }
    var pe=document.getElementById('statusProximity');
    if(pe){pe.textContent=det?d.proximityLevel:'Searching...';pe.style.color=det?'#ffd93d':'#666';}
    var de=document.getElementById('statusDetection');
    if(de){de.textContent=det?'TARGET DETECTED':'Searching...';de.style.color=det?'#00ff64':'#ff6b6b';}
    updateBar(d.rssi,d.targetDetected);
  }).catch(function(){});
}
// Form: validate + countdown
function interceptForm(){
  var f=document.getElementById('saveForm');
  if(!f)return;
  f.addEventListener('submit',function(e){
    if(!validate()){e.preventDefault();showAlert('Please enter a valid MAC address.');return;}
    var cb=document.getElementById('countdown'),s=5;
    cb.style.display='block';
    cb.textContent='Saved! Starting scan in '+s+'s...';
    var t=setInterval(function(){s--;if(s>0)cb.textContent='Saved! Starting scan in '+s+'s...';else clearInterval(t);},1000);
  });
}
// Button actions
function doStop(){
  showConfirm('Stop scanning and return to configuration mode?',function(){
    fetch('/stop-scanning',{method:'POST'}).then(function(){setTimeout(function(){location.reload();},800);}).catch(function(){showAlert('Error stopping scan.');});
  });
}
function doClear(){
  showConfirm('Clear the saved target MAC address?',function(){
    fetch('/clear',{method:'POST'}).then(function(){
      var inp=document.getElementById('macInput');
      if(inp){inp.value='';validate();}
      var dd=document.getElementById('scanDropdown');
      if(dd){dd.style.display='none';dd.selectedIndex=0;}
      document.getElementById('orDivider').style.display='none';
      showAlert('Target MAC cleared.');
    }).catch(function(){showAlert('Error clearing config.');});
  });
}
function doReset(){
  showConfirm('DEVICE RESET: Wipe all saved data and restart?',function(){
    showConfirm('This cannot be undone. Continue?',function(){
      fetch('/device-reset',{method:'POST'}).then(function(){
        showAlert('Device resetting. Reconnect in ~10 seconds.');
        setTimeout(function(){location.reload();},10000);
      }).catch(function(){showAlert('Error during reset.');});
    });
  });
}
// BLE device scan
var _scanPoll=null;
function startScan(){
  var st=document.getElementById('scanStatus');
  var dd=document.getElementById('scanDropdown');
  if(!st||!dd){return;}
  st.textContent='⏳ Starting scan...';
  st.style.color='yellow';
  dd.style.display='none';
  document.getElementById('orDivider').style.display='none';
  fetch('/scan/start',{method:'POST'})
    .then(function(r){
      st.textContent='📡 Server responded ('+r.status+'), parsing...';
      return r.json();
    })
    .then(function(d){
      if(d.error){
        st.textContent='❌ Error: '+d.error;
        st.style.color='red';
        return;
      }
      st.textContent='✓ Scan started! Searching for devices...';
      st.style.color='lime';
      var elapsed=0;
      if(_scanPoll)clearInterval(_scanPoll);
      _scanPoll=setInterval(function(){
        elapsed+=1;
        fetch('/scan/results').then(function(r){return r.json();}).then(function(res){
          if(res.scanning){
            st.textContent='Scanning... '+res.count+' device'+(res.count===1?'':'s')+' found ('+Math.max(0,10-elapsed)+'s remaining)';
          }
          if(!res.scanning){
            clearInterval(_scanPoll);_scanPoll=null;
            populateScanDropdown(res.devices);
          }
        }).catch(function(){clearInterval(_scanPoll);_scanPoll=null;st.textContent='❌ Scan results error';st.style.color='red';});
      },1000);
    })
    .catch(function(e){
      st.textContent='❌ Failed to connect to /scan/start: '+e.message;
      st.style.color='red';
    });
}
function populateScanDropdown(devs){
  var dd=document.getElementById('scanDropdown');
  var od=document.getElementById('orDivider');
  var st=document.getElementById('scanStatus');
  dd.innerHTML='<option value="">-- select a device --</option>';
  if(!devs||!devs.length){st.textContent='No devices found nearby';dd.style.display='none';return;}
  // Sort by RSSI descending (strongest first)
  devs.sort(function(a,b){return b.rssi-a.rssi;});

  // Store devices globally for AP station lookup
  window._scannedDevices=devs;

  // Group by type
  var ble=[],wifi_ap=[],wifi_sta=[];
  devs.forEach(function(d){
    if(d.type===0)ble.push(d);
    else if(d.type===1)wifi_ap.push(d);
    else wifi_sta.push(d);
  });

  function addGroup(arr,label,showStationsBtn){
    if(!arr.length)return;
    var og=document.createElement('optgroup');
    og.label=label;
    arr.forEach(function(d){
      var displayLabel=d.name?d.name+' ('+d.mac+')':d.mac;
      displayLabel+=' ['+d.rssi+' dBm]';
      if(d.channel)displayLabel+=' Ch'+d.channel;
      var o=document.createElement('option');
      o.value=d.mac+'|'+d.type+(showStationsBtn?'|showstations':'');
      o.textContent=displayLabel;
      og.appendChild(o);
    });
    dd.appendChild(og);
  }

  addGroup(ble,'📱 BLE Devices',false);
  addGroup(wifi_ap,'📡 WiFi Networks (click to see connected devices)',true);
  addGroup(wifi_sta,'💻 WiFi Stations',false);

  // Update status with breakdown
  var statusParts=[];
  if(ble.length)statusParts.push(ble.length+' BLE device'+(ble.length===1?'':'s'));
  if(wifi_ap.length)statusParts.push(wifi_ap.length+' WiFi network'+(wifi_ap.length===1?'':'s'));
  if(wifi_sta.length)statusParts.push(wifi_sta.length+' WiFi station'+(wifi_sta.length===1?'':'s'));
  st.textContent='Found: '+statusParts.join(', ')+' - Select one below';

  dd.style.display='block';
  od.style.display='block';
}
function showAPStations(apMAC,apName){
  var st=document.getElementById('scanStatus');
  st.textContent='Loading devices connected to '+apName+'...';
  fetch('/scan/ap-stations?bssid='+encodeURIComponent(apMAC)).then(function(r){return r.json();}).then(function(data){
    if(data.count===0){
      st.textContent='No devices found connected to this network';
      showAlert('No devices currently connected to "'+apName+'".<br><br>This could mean:<br>• No devices are active<br>• Devices are in power-save mode<br>• Network has no clients');
      return;
    }
    st.textContent='Found '+data.count+' device(s) on this network';
    // Show stations in a modal or new dropdown
    showStationsModal(apMAC,apName,data.stations);
  }).catch(function(){st.textContent='Error loading connected devices';});
}
function showStationsModal(apMAC,apName,stations){
  var msg='<strong>Devices connected to:</strong><br>'+apName+' ('+apMAC+')<br><br>';
  msg+='<div style="text-align:left;max-height:300px;overflow-y:auto">';
  stations.forEach(function(s){
    msg+='<div style="padding:8px;margin:4px 0;background:rgba(100,100,255,0.1);border-radius:4px;cursor:pointer" onclick="selectStation(\''+s.mac+'\',2)">';
    msg+='<strong>'+s.mac+'</strong><br>';
    msg+='Signal: '+s.rssi+' dBm | Ch'+s.channel;
    msg+='<br><small style="color:#4ecdc4">Click to track this device</small>';
    msg+='</div>';
  });
  msg+='</div>';
  showAlert(msg,null);
}
function selectStation(mac,type){
  document.getElementById('modal').classList.remove('show');
  var inp=document.getElementById('macInput');
  var typeInp=document.getElementById('targetType');
  inp.value=mac.toUpperCase();
  typeInp.value=type;
  inp.classList.remove('invalid');
  inp.classList.add('valid');
  var hint=document.getElementById('macHint');
  hint.textContent='Selected WiFi station from network scan';
  hint.className='mac-hint ok';
  document.getElementById('trackBtn').style.display='block';
  document.getElementById('scanStatus').textContent='Station selected - ready to track';
}
function pickFromScan(val){
  if(!val)return;
  var parts=val.split('|');
  var mac=parts[0];
  var type=parseInt(parts[1]);
  var showStations=parts[2]==='showstations';

  if(showStations&&type===1){
    // User selected a WiFi AP - show connected devices
    var apName='';
    if(window._scannedDevices){
      var ap=window._scannedDevices.find(function(d){return d.mac===mac&&d.type===1;});
      if(ap)apName=ap.name||ap.mac;
    }
    showAPStations(mac,apName);
    return;
  }

  var inp=document.getElementById('macInput');
  var typeInp=document.getElementById('targetType');

  // Set directly - bypass the input event auto-formatter
  inp.value=mac.toUpperCase();
  typeInp.value=type;
  inp.classList.remove('invalid');
  inp.classList.add('valid');
  var hint=document.getElementById('macHint');
  var typeStr=type===0?'BLE device':(type===1?'WiFi network':'WiFi station');
  hint.textContent='Selected '+typeStr+' from scan';
  hint.className='mac-hint ok';
  // Show the quick-track button
  document.getElementById('trackBtn').style.display='block';
}
// Init
window.addEventListener('DOMContentLoaded',function(){
  var t=localStorage.getItem('theme')||'dark';
  document.body.classList.remove('dark-theme','light-theme');
  document.body.classList.add(t+'-theme');
  initMAC();
  interceptForm();
  startPolling();
});
</script>)html";
}

// Generate full configuration HTML page
String generateConfigHTML() {
    char placeholder[18];
    uint8_t rnd[6];
    esp_fill_random(rnd, sizeof(rnd));
    snprintf(placeholder, sizeof(placeholder), "%02x:%02x:%02x:%02x:%02x:%02x",
             rnd[0], rnd[1], rnd[2], rnd[3], rnd[4], rnd[5]);

    String html;
    html.reserve(16384);
    html += generateHTMLHeader();
    html += generateHTMLStyles();
    html += R"html(</head><body class="dark-theme"><div class="container">)html";
    html += R"html(<h1>OUI-SPY FOXHUNT</h1>)html";
    html += R"html(<div class="info-banner">Set target MAC then tap <strong>Save &amp; Start Scanning</strong>. Signal panel updates live every second.</div>)html";
    html += generateSignalPanel();
    html += R"html(<div class="section"><h3>Scan for Devices</h3>
<div class="scan-row">
<button type="button" class="btn btn-scan btn-sm" onclick="startScan()">&#x1F50D; Scan All Devices</button>
<span class="scan-status" id="scanStatus">Tap scan to discover BLE devices, WiFi networks & stations</span>
</div>
<select class="scan-select" id="scanDropdown" onchange="pickFromScan(this.value)">
<option value="">-- select a device --</option>
</select>
<button type="button" class="btn btn-save" id="trackBtn" style="display:none;width:100%;margin:8px 0" onclick="document.getElementById('saveForm').submit()">&#x1F3AF; Track Selected Device</button>
<div class="or-divider" id="orDivider" style="display:none">&#x2015; or enter manually &#x2015;</div>
</div>)html";
    html += R"html(<form id="saveForm" method="POST" action="/save">)html";
    html += generateMACInputSection(String(placeholder));
    html += generateSettingsToggles();
    html += generateButtons();
    html += R"html(</form>)html";
    html += generateModal();
    html += generateJavaScript();
    html += R"html(</div></body></html>)html";
    return html;
}

// Web server handlers
void startConfigMode() {
    static bool serverStarted = false;
    currentMode = OperatingMode::CONFIG;
    Serial.println("\n=== STARTING FOXHUNT CONFIG MODE ===");
    Serial.println("SSID: " + String(AP_SSID));
    Serial.println("Password: " + String(AP_PASSWORD));
    Serial.println("Initializing WiFi AP...");

    // Configure AP with specific settings for better compatibility
    WiFi.softAPConfig(
        IPAddress(192, 168, 4, 1),   // IP address
        IPAddress(192, 168, 4, 1),   // Gateway
        IPAddress(255, 255, 255, 0)  // Subnet mask
    );

    // Start AP with channel 1 for maximum compatibility
    if (!WiFi.softAP(AP_SSID, AP_PASSWORD, 1, 0, 4)) {
        Serial.println("ERROR: Failed to start WiFi AP! Retrying in 2s...");
        delay(2000);
        if (!WiFi.softAP(AP_SSID, AP_PASSWORD, 1, 0, 4)) {
            Serial.println("FATAL: WiFi AP failed twice. Rebooting.");
            delay(1000);
            ESP.restart();
        }
    }

    delay(500); // Allow AP to fully initialize

    // Verify AP is running
    IPAddress IP = WiFi.softAPIP();
    Serial.println("✓ Access Point created successfully!");
    Serial.println("AP SSID: " + String(AP_SSID));
    Serial.println("AP Password: " + String(AP_PASSWORD));
    Serial.println("AP IP address: " + IP.toString());
    Serial.println("AP MAC address: " + WiFi.softAPmacAddress());
    Serial.println("\n>>> Connect to WiFi '" + String(AP_SSID) + "' and visit:");
    Serial.println(">>> http://" + IP.toString());
    Serial.println(">>> or http://192.168.4.1");
    Serial.println("==============================\n");

    if (!serverStarted) {
    // Web server routes
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
        AsyncResponseStream *response = request->beginResponseStream("text/html");
        response->print(generateHTMLHeader());
        response->print(generateHTMLStyles());
        response->print(F("</head><body class=\"dark-theme\"><div class=\"container\">"));
        response->print(F("<h1>OUI-SPY FOXHUNT</h1>"));
        response->print(F("<div class=\"info-banner\">Set target MAC then tap <strong>Save &amp; Start Scanning</strong>. Signal panel updates live every second.</div>"));
        response->print(generateSignalPanel());

        // Scan section (outside form)
        response->print(F("<div class=\"section\"><h3>Scan for Devices</h3>"
            "<div class=\"scan-row\">"
            "<button type=\"button\" class=\"btn btn-scan btn-sm\" onclick=\"startScan()\">&#x1F50D; Scan All Devices</button>"
            "<span class=\"scan-status\" id=\"scanStatus\">Tap scan to discover BLE devices, WiFi networks &amp; stations</span>"
            "</div>"
            "<select class=\"scan-select\" id=\"scanDropdown\" onchange=\"pickFromScan(this.value)\">"
            "<option value=\"\">-- select a device --</option>"
            "</select>"
            "<button type=\"button\" class=\"btn btn-save\" id=\"trackBtn\" style=\"display:none;width:100%;margin:8px 0\" onclick=\"document.getElementById('saveForm').submit()\">&#x1F3AF; Track Selected Device</button>"
            "<div class=\"or-divider\" id=\"orDivider\" style=\"display:none\">&#x2015; or enter manually &#x2015;</div>"
            "</div>"));

        // Form
        response->print(F("<form id=\"saveForm\" method=\"POST\" action=\"/save\">"));

        char placeholder[18];
        uint8_t rnd[6];
        esp_fill_random(rnd, sizeof(rnd));
        snprintf(placeholder, sizeof(placeholder), "%02x:%02x:%02x:%02x:%02x:%02x",
                 rnd[0], rnd[1], rnd[2], rnd[3], rnd[4], rnd[5]);
        response->print(generateMACInputSection(String(placeholder)));
        response->print(generateSettingsToggles());
        response->print(generateButtons());
        response->print(F("</form>"));
        response->print(generateModal());
        response->print(generateJavaScript());
        response->print(F("</div></body></html>"));
        request->send(response);
    });

    // Live status endpoint
    server.on("/status", HTTP_GET, [](AsyncWebServerRequest *request){
        // Build JSON response with current status
        if (targetDetected && (millis() - lastTargetSeen < TARGET_LOST_TIMEOUT)) {
            lastProximityLevel = getProximityLevel(currentRSSI);
        } else {
            lastProximityLevel = "No Signal";
        }

        char jsonBuf[320];
        snprintf(jsonBuf, sizeof(jsonBuf),
            "{\"mode\":\"%s\",\"targetMAC\":\"%s\",\"rssi\":%d,\"targetDetected\":%s,"
            "\"proximityLevel\":\"%s\",\"buzzerEnabled\":%s,\"ledEnabled\":%s}",
            currentMode == OperatingMode::CONFIG ? "CONFIG" : "TRACKING",
            targetMAC.c_str(),
            (int)currentRSSI,
            targetDetected ? "true" : "false",
            lastProximityLevel.c_str(),
            buzzerEnabled ? "true" : "false",
            ledEnabled ? "true" : "false"
        );
        request->send(200, "application/json", jsonBuf);
    });

    // Save configuration endpoint
    server.on("/save", HTTP_POST, [](AsyncWebServerRequest *request){
        if (request->hasParam("targetMAC", true)) {
            targetMAC = request->getParam("targetMAC", true)->value();
            targetMAC.trim();
            targetMAC.toUpperCase(); // Ensure consistent case for comparison

            if (!isValidMAC(targetMAC)) {
                request->send(400, "text/html",
                    "<!DOCTYPE html><html><head><meta charset='UTF-8'>"
                    "<meta http-equiv='refresh' content='3;url=/'>"
                    "<title>Invalid MAC</title>"
                    "<style>body{font-family:sans-serif;background:#1a1a1a;color:#e0e0e0;"
                    "text-align:center;padding:40px}.err{color:#ff6b6b;"
                    "background:rgba(255,0,0,.1);border:1px solid #ff6b6b;"
                    "padding:20px;border-radius:8px;display:inline-block}</style></head>"
                    "<body><div class='err'><h2>&#x26A0; Invalid MAC Address</h2>"
                    "<p>Format must be XX:XX:XX:XX:XX:XX</p>"
                    "<p>Example: <code>AB:CD:EF:12:34:56</code></p>"
                    "<p>Redirecting back in 3 seconds...</p></div></body></html>");
                return;
            }

            // Get target type (0=BLE, 1=WiFi AP, 2=WiFi Station)
            if (request->hasParam("targetType", true)) {
                uint8_t type = request->getParam("targetType", true)->value().toInt();
                targetType = (TargetType)type;
            } else {
                targetType = TargetType::BLE; // Default to BLE if not specified
            }

            // Process buzzer and LED toggles
            buzzerEnabled = request->hasParam("buzzerEnabled", true);
            ledEnabled = request->hasParam("ledEnabled", true);

            Serial.println("Received target MAC: " + targetMAC);
            Serial.print("Target type: ");
            Serial.println(targetType == TargetType::BLE ? "BLE" :
                          targetType == TargetType::WIFI_AP ? "WiFi Network" : "WiFi Station");
            Serial.println("Buzzer enabled: " + String(buzzerEnabled ? "Yes" : "No"));
            Serial.println("LED enabled: " + String(ledEnabled ? "Yes" : "No"));
            saveConfiguration();

            String responseHTML = R"html(
<!DOCTYPE html>
<html>
<head>
    <meta charset="UTF-8">
    <meta http-equiv="refresh" content="2;url=/">
    <title>Configuration Saved</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
        body {
            font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif;
            margin: 0;
            padding: 20px;
            background: #1a1a1a;
            color: #e0e0e0;
            text-align: center;
        }
        .container {
            max-width: 600px;
            margin: 0 auto;
            background: #2d2d2d;
            padding: 40px;
            border-radius: 12px;
            box-shadow: 0 4px 20px rgba(0,0,0,0.3);
        }
        h1 {
            color: #ffffff;
            margin-bottom: 30px;
            font-weight: 300;
        }
        .success {
            background: #1a4a3a;
            color: #4ade80;
            border: 1px solid #166534;
            padding: 20px;
            border-radius: 8px;
            margin: 30px 0;
        }
        p {
            line-height: 1.6;
            margin: 15px 0;
        }
        .btn {
            display: inline-block;
            background: linear-gradient(135deg, #00c853 0%, #64dd17 100%);
            color: white;
            padding: 15px 30px;
            text-decoration: none;
            border-radius: 8px;
            margin-top: 20px;
            font-weight: 600;
            transition: all 0.3s;
        }
        .btn:hover {
            transform: translateY(-2px);
            box-shadow: 0 8px 20px rgba(0, 200, 83, 0.4);
        }
    </style>
</head>
<body>
    <div class="container">
        <h1>Configuration Saved</h1>
        <div class="success">
            <p><strong>Target MAC configured successfully!</strong></p>
            <p>Redirecting to main page...</p>
        </div>
        <p>The device is now tracking your target device.</p>
        <p>Click below if not redirected automatically:</p>
        <a href="/" class="btn">Go to Main Page</a>
    </div>
</body>
</html>
)html";

            request->send(200, "text/html", responseHTML);

            // Schedule mode switch for 5 seconds from now
            Serial.println("[DEBUG] Scheduling mode switch to TRACKING in 5 seconds");
            modeSwitchScheduled = millis() + 5000;

            Serial.println("Mode switch scheduled for 5 seconds from now");
            Serial.println("==============================\n");
        } else {
            request->send(400, "text/plain", "Missing target MAC");
        }
    });

    // Clear configuration endpoint
    server.on("/clear", HTTP_POST, [](AsyncWebServerRequest *request){
        targetMAC = "";
        saveConfiguration();
        Serial.println("Target MAC cleared");

        request->send(200, "text/plain", "Target cleared");
    });

    // Device reset endpoint
    server.on("/device-reset", HTTP_POST, [](AsyncWebServerRequest *request){
        request->send(200, "text/plain", "Device reset initiated");

        // Schedule device reset (non-blocking)
        deviceResetScheduled = millis() + 1000; // 1 second delay
    });

    // Stop scanning and return to config mode endpoint
    server.on("/stop-scanning", HTTP_POST, [](AsyncWebServerRequest *request){
        request->send(200, "text/plain", "Stopping scan and returning to config mode");

        if (currentMode == OperatingMode::TRACKING) {
            // Stop BLE scanning if applicable
            if (targetType == TargetType::BLE && pBLEScan) {
                pBLEScan->stop();
            }

            // Stop WiFi promiscuous mode if tracking WiFi station
            if (targetType == TargetType::WIFI_STATION) {
                esp_wifi_set_promiscuous(false);
            }

            // Deinitialize BLE to free resources if it was used
            if (targetType == TargetType::BLE && NimBLEDevice::getInitialized()) {
                NimBLEDevice::deinit(true);
            }

            // Turn off buzzer and LED
            ledcWrite(BUZZER_CHANNEL, 0);
            ledOff();
            isBeeping = false;

            // Reset tracking state
            targetDetected = false;
            currentRSSI = -100;
            firstDetection = true;
            sessionFirstDetection = true;

            // Switch back to config mode
            currentMode = OperatingMode::CONFIG;

            // Only print debug info if Serial is connected (non-blocking)
            if (Serial) {
                Serial.println("\n=== STOPPING TRACKING MODE ===");
                if (targetType == TargetType::BLE) {
                    Serial.println("✓ BLE scanning stopped");
                    Serial.println("✓ BLE deinitialized");
                } else if (targetType == TargetType::WIFI_AP) {
                    Serial.println("✓ WiFi AP scanning stopped");
                } else {
                    Serial.println("✓ WiFi Station tracking stopped");
                }
                Serial.println("✓ Returned to configuration mode");
                Serial.println("[DEBUG] Current mode after stop: CONFIG");
                Serial.println("✓ Manual stop - config mode will stay active");
                Serial.println("Config portal: http://" + WiFi.softAPIP().toString());
                Serial.println("=== STOP TRACKING COMPLETE ===");
                Serial.println("==============================\n");
            }
        }
    });

    // BLE discovery scan: start (now includes WiFi scan)
    server.on("/scan/start", HTTP_POST, [](AsyncWebServerRequest *request){
        Serial.println("[DEBUG] /scan/start endpoint called");
        Serial.printf("[DEBUG] Current mode: %s\n", currentMode == OperatingMode::TRACKING ? "TRACKING" : "CONFIG");
        Serial.printf("[DEBUG] Scan in progress: %s\n", scanInProgress ? "YES" : "NO");
        if (currentMode == OperatingMode::TRACKING) {
            Serial.println("[DEBUG] Rejecting scan - device in TRACKING mode");
            request->send(409, "application/json", "{\"error\":\"Device is in tracking mode\"}");
            return;
        }
        if (scanInProgress) {
            Serial.println("[DEBUG] Scan already running");
            request->send(200, "application/json", "{\"status\":\"already_running\"}");
            return;
        }
        Serial.println("[DEBUG] Starting scan...");
        scanResultCount = 0;
        scanInProgress  = true;
        scanComplete    = false;

        // Start WiFi network scan first
        startWiFiNetworkScan();
        // Start WiFi station detection
        startWiFiStationScan();

        request->send(200, "application/json", "{\"status\":\"started\",\"duration\":10}");
        Serial.println("[SCAN] Comprehensive scan started (BLE + WiFi)");
    });

    // BLE discovery scan: results
    server.on("/scan/results", HTTP_GET, [](AsyncWebServerRequest *request){
        String json = "{\"scanning\":";
        json += scanInProgress ? "true" : "false";
        json += ",\"count\":";
        json += scanResultCount;
        json += ",\"devices\":[";
        for (int i = 0; i < scanResultCount; i++) {
            if (i) json += ",";
            json += "{\"mac\":\"";
            json += scanResults[i].mac;
            json += "\",\"name\":\"";
            json += scanResults[i].name;
            json += "\",\"rssi\":";
            json += scanResults[i].rssi;
            json += ",\"type\":";
            json += scanResults[i].type;
            json += ",\"channel\":";
            json += scanResults[i].channel;
            json += "}";
        }
        json += "]}";
        request->send(200, "application/json", json);
    });

    // Get stations connected to specific AP
    server.on("/scan/ap-stations", HTTP_GET, [](AsyncWebServerRequest *request){
        if (!request->hasParam("bssid")) {
            request->send(400, "application/json", "{\"error\":\"Missing bssid parameter\"}");
            return;
        }

        String targetBSSID = request->getParam("bssid")->value();
        targetBSSID.toUpperCase();

        // Parse BSSID string to bytes
        uint8_t bssidBytes[6];
        unsigned int temp[6];
        if (sscanf(targetBSSID.c_str(), "%X:%X:%X:%X:%X:%X",
                   &temp[0], &temp[1], &temp[2],
                   &temp[3], &temp[4], &temp[5]) != 6) {
            request->send(400, "application/json", "{\"error\":\"Invalid BSSID format\"}");
            return;
        }
        for (int i = 0; i < 6; i++) {
            bssidBytes[i] = (uint8_t)temp[i];
        }

        String json = "{\"bssid\":\"";
        json += targetBSSID;
        json += "\",\"stations\":[";

        taskENTER_CRITICAL(&wifiMux);
        int matchCount = 0;
        for (int i = 0; i < wifiStationCount; i++) {
            // Check if station is connected to this AP (no time limit - data from scan)
            if (memcmp(wifiStations[i].bssid, bssidBytes, 6) == 0) {

                if (matchCount > 0) json += ",";

                json += "{\"mac\":\"";
                char macStr[18];
                snprintf(macStr, sizeof(macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
                         wifiStations[i].mac[0], wifiStations[i].mac[1], wifiStations[i].mac[2],
                         wifiStations[i].mac[3], wifiStations[i].mac[4], wifiStations[i].mac[5]);
                json += macStr;
                json += "\",\"rssi\":";
                json += wifiStations[i].rssi;
                json += ",\"channel\":";
                json += wifiStations[i].channel;
                json += "}";
                matchCount++;
            }
        }
        taskEXIT_CRITICAL(&wifiMux);

        json += "],\"count\":";
        json += matchCount;
        json += "}";

        request->send(200, "application/json", json);
    });

    // Catchall handler for 404s - redirect to main page
    server.onNotFound([](AsyncWebServerRequest *request){
        Serial.println("404 request for: " + request->url());
        request->redirect("/");
    });

    // Add CORS headers for better compatibility
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Methods", "GET, POST");
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Headers", "Content-Type");

    server.begin();
    Serial.println("✓ Web server started successfully!");

    // Start mDNS responder for easy access via foxhunter.local
    if (MDNS.begin("foxhunter")) {
        Serial.println("✓ mDNS responder started");
        Serial.println(">>> You can also access via: http://foxhunter.local");
        MDNS.addService("http", "tcp", 80);
    } else {
        Serial.println("⚠ mDNS responder failed to start (not critical)");
    }

    Serial.println("✓ Waiting for client connections...");
    serverStarted = true;
    } // end if (!serverStarted)
}

// BLE callback for device detection
class MyAdvertisedDeviceCallbacks: public NimBLEAdvertisedDeviceCallbacks {
    void onResult(NimBLEAdvertisedDevice* advertisedDevice) {
        if (currentMode != OperatingMode::TRACKING || !advertisedDevice) return;
        if (targetType != TargetType::BLE) return; // Only process if tracking BLE

        String deviceMAC = advertisedDevice->getAddress().toString().c_str();
        deviceMAC.toUpperCase();

        // Check if this is our target
        if (deviceMAC == targetMAC) {
            int newRSSI = advertisedDevice->getRSSI();

            // Validate RSSI is within reasonable bounds (add bounds checking)
            // RSSI cannot be positive (physically impossible) or below detection limit
            if (newRSSI > 0) {
                Serial.printf("Warning: Invalid RSSI %d (positive) - capping to 0\n", newRSSI);
                newRSSI = 0;
            }
            if (newRSSI < -100) {
                Serial.printf("Warning: Invalid RSSI %d (too weak) - capping to -100\n", newRSSI);
                newRSSI = -100;
            }

            // Only update if RSSI is within valid range
            if (newRSSI >= -100 && newRSSI <= 0) {
                taskENTER_CRITICAL(&bleMux);
                currentRSSI = newRSSI;
                lastTargetSeen = millis();
                targetDetected = true;
                newTargetDetected = true;
                taskEXIT_CRITICAL(&bleMux);
            }
        }
    }
};

// WiFi tracking for AP and Station targets
void updateWiFiTracking() {
    if (currentMode != OperatingMode::TRACKING) return;
    if (targetType == TargetType::BLE) return; // Only for WiFi targets

    if (targetType == TargetType::WIFI_AP) {
        // Scan for specific WiFi network
        int n = WiFi.scanComplete();
        if (n == WIFI_SCAN_FAILED || n >= 0) {
            // Previous scan complete or failed, start new one
            WiFi.scanDelete();
            WiFi.scanNetworks(true, false, false, 100); // Quick async scan
        } else if (n == WIFI_SCAN_RUNNING) {
            // Check results while scanning
            n = WiFi.scanComplete();
            if (n > 0) {
                for (int i = 0; i < n; i++) {
                    String bssid = WiFi.BSSIDstr(i);
                    bssid.toUpperCase();
                    if (bssid == targetMAC) {
                        int rssi = WiFi.RSSI(i);
                        if (rssi >= -100 && rssi <= 0) {
                            currentRSSI = rssi;
                            lastTargetSeen = millis();
                            targetDetected = true;
                            if (!newTargetDetected) newTargetDetected = true;
                        }
                        break;
                    }
                }
            }
        }
    } else if (targetType == TargetType::WIFI_STATION) {
        // Check promiscuous mode captures for target station
        taskENTER_CRITICAL(&wifiMux);
        for (int i = 0; i < wifiStationCount; i++) {
            char macStr[18];
            snprintf(macStr, sizeof(macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
                     wifiStations[i].mac[0], wifiStations[i].mac[1], wifiStations[i].mac[2],
                     wifiStations[i].mac[3], wifiStations[i].mac[4], wifiStations[i].mac[5]);

            if (String(macStr) == targetMAC) {
                if (millis() - wifiStations[i].lastSeen < 2000) { // Recent detection
                    currentRSSI = wifiStations[i].rssi;
                    lastTargetSeen = millis();
                    targetDetected = true;
                    if (!newTargetDetected) newTargetDetected = true;
                }
                break;
            }
        }
        taskEXIT_CRITICAL(&wifiMux);
    }
}

// Start tracking mode
void startTrackingMode() {
    Serial.println("[DEBUG] startTrackingMode() called");
    Serial.print("[DEBUG] Target MAC: ");
    Serial.println(targetMAC);

    if (targetMAC.length() == 0) {
        Serial.println("No target MAC configured, staying in config mode");
        return;
    }

    Serial.print("[DEBUG] Switching from ");
    Serial.print(currentMode == OperatingMode::TRACKING ? "TRACKING" : "CONFIG");
    Serial.println(" to TRACKING");

    currentMode = OperatingMode::TRACKING;

    // Reset session detection flag for new hunting session
    sessionFirstDetection = true;
    firstDetection = true;
    targetDetected = false;
    currentRSSI = -100;

    // Keep the web server running so Live Status is accessible
    // The /status endpoint will continue to work in tracking mode
    Serial.println("\n==============================");
    Serial.println("=== STARTING FOXHUNT TRACKING MODE ===");
    Serial.print("Target MAC: ");
    Serial.println(targetMAC);
    Serial.print("Target Type: ");
    Serial.println(targetType == TargetType::BLE ? "BLE" :
                  targetType == TargetType::WIFI_AP ? "WiFi Network" : "WiFi Station");
    Serial.println("Web interface: http://" + WiFi.softAPIP().toString());
    Serial.println("==============================\n");

    // Initialize tracking based on target type
    if (targetType == TargetType::BLE) {
        // BLE tracking setup
        // Stop any running scan before (re)initializing to avoid double-start crash
        if (pBLEScan != nullptr && NimBLEDevice::getInitialized()) {
            pBLEScan->stop();
        }

        // Initialize BLE with error handling
        if (!NimBLEDevice::getInitialized()) {
            NimBLEDevice::init("");
            if (!NimBLEDevice::getInitialized()) {
                Serial.println("ERROR: BLE initialization failed!");
                return;
            }
        }

        // Set maximum TX power for better range
        NimBLEDevice::setPower(ESP_PWR_LVL_P9);

        // Configure BLE scan
        pBLEScan = NimBLEDevice::getScan();
        if (!pBLEScan) {
            Serial.println("ERROR: Failed to get BLE scan object!");
            return;
        }

        static MyAdvertisedDeviceCallbacks bleCallbacks;
        pBLEScan->setAdvertisedDeviceCallbacks(&bleCallbacks);
        // 70ms interval / 60ms window = ~87% BLE duty cycle.
        // Single-device foxhunting, one WiFi client (1 req/sec) — 13% WiFi time is sufficient.
        // Yields ~14 RSSI readings/sec for sharp directional sensing.
        pBLEScan->setInterval(112);   // 70ms (units of 0.625ms)
        pBLEScan->setWindow(96);      // 60ms scan window
        pBLEScan->setActiveScan(true);
        pBLEScan->setDuplicateFilter(false);

        // Start continuous scanning
        if (!pBLEScan->start(0, nullptr, false)) {
            Serial.println("ERROR: Failed to start BLE scanning!");
            return;
        }

        Serial.println("✓ BLE tracking started!");
    }
    else if (targetType == TargetType::WIFI_AP) {
        // WiFi AP tracking - use periodic scanning
        WiFi.mode(WIFI_AP_STA); // Enable both modes
        WiFi.scanNetworks(true, false, false, 100); // Start first async scan
        Serial.println("✓ WiFi AP tracking started!");
    }
    else if (targetType == TargetType::WIFI_STATION) {
        // WiFi Station tracking - use promiscuous mode
        WiFi.mode(WIFI_AP_STA);
        wifiStationCount = 0;

        wifi_promiscuous_filter_t filter;
        filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;

        esp_wifi_set_promiscuous_rx_cb(wifiPromiscuousCallback);
        esp_wifi_set_promiscuous_filter(&filter);
        esp_wifi_set_promiscuous(true);

        Serial.println("✓ WiFi Station tracking started (promiscuous mode)!");
    }

    // Queue startup ready signal (non-blocking)
    startBeepSequence(SEQ_ASCENDING);
}

// Setup function
void setup() {
    Serial.begin(115200);
    delay(100); // Allow serial to stabilize

    Serial.println("\n==============================");
    Serial.println("=== OUI-SPY FOXHUNT MODE ===");
    Serial.println("==============================");
    Serial.println("Device Type: Seeed Xiao ESP32-S3");
    Serial.println("Hardware: ESP32-S3 @ 240MHz");
    Serial.println("Buzzer: GPIO3");
    Serial.println("LED: GPIO21");
    Serial.println("Target: Single MAC address");
    Serial.println("Mode: REALTIME RSSI-based proximity beeping");
    Serial.println("Range: 5s (WEAK) to 100ms (STRONG)");
    Serial.print("Initial mode: ");
    Serial.println(currentMode == OperatingMode::CONFIG ? "CONFIG" : "TRACKING");
    Serial.println("==============================\n");
    Serial.println("Initializing...");

    // Check for previous panic state
    checkForPanic();

    // Print error log if any exists
    printErrorLog();

    // Setup buzzer - initialize to 1kHz for proximity beeps
    ledcSetup(BUZZER_CHANNEL, 1000, 8);  // channel, 1kHz, 8-bit resolution
    ledcAttachPin(BUZZER_PIN, BUZZER_CHANNEL);

    // Setup LED (inverted logic - HIGH = OFF for Xiao ESP32-S3)
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, HIGH);

    singleBeep(); // Startup test beep

    Serial.println("\n--- MAC Address Configuration ---");

    // STEALTH MODE: Full MAC randomization
    // WiFi driver must be initialized before esp_wifi_set_mac() will succeed
    WiFi.mode(WIFI_AP);
    uint8_t newMAC[6];
    WiFi.macAddress(newMAC);

    // Print original MAC
    Serial.print("Original MAC:    ");
    for (int i = 0; i < 6; i++) {
        Serial.printf("%02X", newMAC[i]);
        if (i < 5) Serial.print(":");
    }
    Serial.println();

    // STEALTH MODE: Randomize ALL 6 bytes for maximum anonymity
    esp_fill_random(newMAC, 6);
    // Ensure it's a valid locally administered address
    newMAC[0] |= 0x02; // Set locally administered bit
    newMAC[0] &= 0xFE; // Clear multicast bit

    // Set the randomized MAC for the AP interface only (STA not active in WIFI_AP mode)
    esp_wifi_set_mac(WIFI_IF_AP, newMAC);

    Serial.print("Randomized MAC:  ");
    for (int i = 0; i < 6; i++) {
        Serial.printf("%02X", newMAC[i]);
        if (i < 5) Serial.print(":");
    }
    Serial.println(" (Stealth Mode)");
    Serial.println("--- MAC Randomization Complete ---\n");

    // Load configuration
    loadConfiguration();

    // Start in configuration mode
    startConfigMode();
}

// Main loop
void loop() {
    unsigned long currentTime = millis();

    // Handle scheduled mode switch
    if (modeSwitchScheduled > 0 && currentTime >= modeSwitchScheduled) {
        Serial.println("[DEBUG] Executing scheduled mode switch");
        modeSwitchScheduled = 0;
        startTrackingMode();
        return;
    }

    // Handle scheduled device reset
    if (deviceResetScheduled > 0 && currentTime >= deviceResetScheduled) {
        deviceResetScheduled = 0;
        Serial.println("Device reset triggered");

        // Clear NVS and restart
        preferences.begin("tracker", false);
        preferences.clear();
        preferences.end();

        delay(1000);
        ESP.restart();
        return;
    }

    // Handle comprehensive discovery scan (config mode, triggered by /scan/start)
    if (scanInProgress && currentMode == OperatingMode::CONFIG) {
        static bool scanStarted = false;
        static unsigned long scanStartTime = 0;

        if (!scanStarted) {
            scanStarted = true;
            scanStartTime = millis();

            // Init BLE if needed (leave initialized after scan - deinit causes crash)
            if (!NimBLEDevice::getInitialized()) NimBLEDevice::init("");
            pBLEScan = NimBLEDevice::getScan();
            if (pBLEScan) {
                pBLEScan->stop(); // ensure clean state
                pBLEScan->clearResults();
                pBLEScan->setAdvertisedDeviceCallbacks(&discoveryCallbacks);
                pBLEScan->setInterval(80);
                pBLEScan->setWindow(64);
                pBLEScan->setActiveScan(true);
                pBLEScan->setDuplicateFilter(false);
                pBLEScan->start(8, [](NimBLEScanResults r){
                    // BLE scan complete callback
                    Serial.printf("[SCAN] BLE complete: %d BLE devices found\n", scanResultCount);
                    pBLEScan = nullptr;
                }, false);
                Serial.println("[SCAN] Comprehensive scan running (10s) - BLE + WiFi...");
            } else {
                scanInProgress = false;
                scanStarted    = false;
            }
        }

        // Check WiFi network scan progress
        if (wifiScanInProgress) {
            int n = WiFi.scanComplete();
            if (n >= 0) {
                addWiFiScanResultsToList();
            }
        }

        // Stop WiFi station scan after 10 seconds total
        if (scanStarted && (millis() - scanStartTime >= 10000)) {
            if (wifiStationScanActive) {
                stopWiFiStationScan();
            }
            scanInProgress = false;
            scanComplete = true;
            Serial.printf("[SCAN] All scans complete: %d total devices found\n", scanResultCount);
        }

        // Reset flag when scan finishes so a second scan works
        if (!scanInProgress && scanStarted) {
            scanStarted = false;
        }
    }

    // Mode-specific handling
    if (currentMode == OperatingMode::CONFIG) {
        // Stay in config mode - user must explicitly click "Start Scanning"
        // No automatic timeout switching to tracking mode

        // Monitor WiFi client connections
        uint8_t currentClientCount = WiFi.softAPgetStationNum();
        if (currentClientCount != lastClientCount) {
            if (currentClientCount > lastClientCount) {
                Serial.println("\n[CLIENT CONNECTED]");
                Serial.print("[DEBUG] Total clients connected: ");
                Serial.println(currentClientCount);
                Serial.println("[DEBUG] Client can now access web portal at http://" + WiFi.softAPIP().toString());
            } else {
                Serial.println("\n[CLIENT DISCONNECTED]");
                Serial.print("[DEBUG] Total clients connected: ");
                Serial.println(currentClientCount);
            }
            lastClientCount = currentClientCount;
        }

        static unsigned long lastConfigDebug = 0;
        if (currentTime - lastConfigDebug >= 10000) {
            Serial.println("[DEBUG] In CONFIG mode loop");
            Serial.print("[DEBUG] Connected clients: ");
            Serial.println(currentClientCount);
            lastConfigDebug = currentTime;
        }
    }
    else if (currentMode == OperatingMode::TRACKING) {
        // Update WiFi tracking if applicable
        if (targetType != TargetType::BLE) {
            updateWiFiTracking();
        }

        // Handle target detection messages (reduced serial spam)
        if (newTargetDetected) {
            newTargetDetected = false;

            // Only play three same-tone beeps on FIRST detection of hunting session
            if (sessionFirstDetection) {
                startBeepSequence(SEQ_DETECTION);
                sessionFirstDetection = false;
                Serial.println("✓ TARGET ACQUIRED!");
            } else if (firstDetection) {
                // Silent reacquisition after loss
                firstDetection = false;
                Serial.println("✓ TARGET REACQUIRED!");
            }
        }

        // Tick the non-blocking beep sequencer every loop iteration
        tickBeepSequencer();

        // Handle proximity beeping (only when no startup/detection sequence is playing)
        if (!isSequencePlaying() && targetDetected && (currentTime - lastTargetSeen < TARGET_LOST_TIMEOUT)) {
            handleProximityBeeping();

            // Print RSSI for visual fox hunting feedback (reduced frequency)
            static unsigned long lastRSSIPrint = 0;
            if (currentTime - lastRSSIPrint >= RSSI_PRINT_INTERVAL) {
                Serial.print("RSSI: ");
                Serial.print(currentRSSI);
                Serial.print(" dBm | ");
                Serial.println(getProximityLevel(currentRSSI));
                lastRSSIPrint = currentTime;
            }
        } else if (currentTime - lastTargetSeen >= TARGET_LOST_TIMEOUT) {
            // Target lost - INSTANT response
            if (targetDetected) { // Only print once when lost
                Serial.println("❌ TARGET LOST - Searching...");
            }
            targetDetected = false;
            firstDetection = true;

            // Cancel any playing sequence and silence buzzer immediately
            seqCurrent = nullptr;
            ledcWrite(BUZZER_CHANNEL, 0);
            ledOff();
            isBeeping = false;
        }

        return;
    }
}