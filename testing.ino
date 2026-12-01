#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <TFT_eSPI.h>
#include <max6675.h>
#include <RTClib.h>
#include <qrcode_espi.h>
#include <HX711.h>
#include <math.h>
#include <time.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

// #include "Logo_IPB.h"
#include "Logo_SMKN_4_Bogor.h"
// #include "Logo_Tekom.h"

// =====================================================
// KONFIGURASI API & SERVER (SMART GREEN COMPOSTER)
// =====================================================
// Catatan: Ganti IP di bawah sesuai IP komputer server (misal: "http://172.16.12.69:8000" atau domain produksi)
const char* serverBaseUrl       = "http://172.16.12.69:8000";
const char* serverUrlTelemetry  = "http://172.16.12.69:8000/api/v1/devices/telemetry";
const char* serverUrlCommandAck = "http://172.16.12.69:8000/api/v1/devices/commands/ack";
const char* deviceApiKey        = "k5A9jdPJ3POHWKtkO6fNTxAgYoPQpUk7"; // API Key terdaftar untuk SGC-BGR-001
const char* kodeAlat            = "SGC-BGR-001";

// =====================================================
// USER PINOUT
// =====================================================
#define TFT_BL    32
#define TC_CS     15
#define TC_SCK    14
#define TC_SO     12
#define I2C_SDA   21
#define I2C_SCL   22

#define RELAY_CH1 25
#define RELAY_CH2 26
#define RELAY_ON  LOW
#define RELAY_OFF HIGH

#define SSR_HEATER 33
#define SSR_ON     HIGH
#define SSR_OFF    LOW

#define HX711_DT   34
#define HX711_SCK  13

uint16_t calData[5] = { 300, 3600, 300, 3600, 7 };

// =====================================================
// OBJECTS
// =====================================================
TFT_eSPI tft = TFT_eSPI();
QRcode_eSPI qrcode(&tft);

MAX6675 thermocouple(TC_SCK, TC_CS, TC_SO);
RTC_DS3231 rtc;
WebServer server(80);
DNSServer dnsServer;
WiFiClientSecure netClient;
HTTPClient httpClient;
Preferences prefs;
HX711 scale;

// =====================================================
// APP STATE (STATE MACHINE)
// =====================================================
enum ScreenState { SCR_BOOT1, SCR_BOOT2, SCR_DASH1, SCR_DASH2, SCR_WIFI_QR };
ScreenState screenState = SCR_BOOT1;

enum SystemState {
    ST_IDLE,
    ST_WEIGHT_INPUT,
    ST_READY_TO_START, // STATE BARU: Menunggu user menekan start
    ST_PROCESS,
    ST_WEIGHT_OUTPUT,
    ST_FINISHED
};
SystemState sysState = ST_IDLE;
bool isPaused = false;
bool pauseBlinkOn = false;

uint32_t screenStartMs = 0;
uint32_t lastTempRead = 0;
uint32_t lastRtcRead = 0;
uint32_t lastUiRefresh = 0;
uint32_t lastTouchPoll = 0;
uint32_t lastWifiCheck = 0;
uint32_t lastLoadCellRead = 0;
uint32_t portalEnteredMs = 0;

const uint32_t TEMP_INTERVAL     = 500;
const uint32_t RTC_INTERVAL      = 1000;
const uint32_t UI_INTERVAL       = 200;
const uint32_t TOUCH_INTERVAL    = 30;
const uint32_t WIFI_INTERVAL     = 1000;
const uint32_t LOADCELL_INTERVAL = 200;

bool rtcOK = false;
bool wifiPortalActive = false;
bool reconnectPending = false;
bool rtcSyncedThisSession = false;
wl_status_t lastWiFiStatus = WL_DISCONNECTED;

float tempC = NAN;
float lastShownTemp = -9999.0f;
uint32_t lastValidTempMs = 0;  // Timestamp terakhir sensor suhu baca valid (safety heater)

// ===== LOAD CELL & MEASUREMENT STATE =====
bool scaleReady = false;           
float weightFilteredGrams = 0.0f;    
float lastShownWeight = -9999.0f;
float beratAwal = 0.0f;
float beratAkhir = 0.0f;

// ===== HX711 PERSISTENT TARE =====
long scaleOffset = 0;
bool scaleOffsetStored = false;
float scaleCalibrationFactor = 22.58f;

uint32_t countdownTotalSec = 60 * 60;
uint32_t countdownRemainSec = 60 * 60;
uint32_t countdownLastTick = 0;

// touch
bool touchDown = false;
uint16_t touchStartX = 0, touchStartY = 0;
uint32_t touchStartMs = 0;

// cache
char dateBuf[20] = "-";
char timeBuf[8] = "--.--";
char lastDateDrawn[20] = "";
char lastTimeDrawn[8] = "";
char wifiBuf[16] = "OFF";
char lastWifiDrawn[16] = "";
char lastCountdownDrawn[16] = "";

// warna
bool darkMode = true;
uint16_t COL_BG, COL_PANEL, COL_TEXT, COL_MUTED, COL_ACCENT, COL_WARN, COL_OK, COL_BTN, COL_BTN_TEXT;

// tombol
struct Button { int16_t x, y, w, h; };
Button btnStart   = { 18, 92, 120, 120 };
Button btnRefresh = { 18, 222, 120, 40 }; 
Button btnWifiCfg = { 80, 90,  320, 50 };
Button btnTare    = { 80, 180, 320, 50 };
Button btnBack    = { 20, 270, 90, 32 };
Button btnNext    = { 416, 128, 50, 64 }; 
Button btnPrev    = { 14, 128, 50, 64 };  

// WiFi AP setup
String setupApSsid = "ESP32-Setup";
String setupApPass = "12345678";
IPAddress apIP(192, 168, 4, 1);
IPAddress apGW(192, 168, 4, 1);
IPAddress apSN(255, 255, 255, 0);

// NTP
const char* NTP_SERVER_1 = "pool.ntp.org";
const char* NTP_SERVER_2 = "time.google.com";
const long GMT_OFFSET_SEC = 7 * 3600;
const int DAYLIGHT_OFFSET_SEC = 0;

// =====================================================
// HEATER CONTROL & CONFIG
// =====================================================
float HEATER_MIN_TEMP_C  = 25.0f;  
float HEATER_TRIP_TEMP_C = 100.0f; 
const uint32_t HEATER_COOLDOWN_MS = 30000;

float tempFiltered = NAN;
bool heaterInCooldown = false;
uint32_t heaterCooldownStart = 0;

// ST_FINISHED auto-reset timer
uint32_t finishedAtMs = 0;

// =====================================================
// RELAY SEQUENCER (DINAMO)
// =====================================================
const uint32_t RELAY_RIGHT_MS  = 30000; 
const uint32_t RELAY_LEFT_MS   = 3000;   
const uint32_t RELAY_BRAKE_MS  = 700;    // Dead-time kedua relay OFF saat ganti arah (cegah macet)
const float    RELAY_TEMP_HYST = 3.0f;   // Hysteresis suhu (°C) agar tidak chattering di threshold

uint32_t relayStepStartMs = 0;
bool relayActiveCh1 = true;
bool relayInBrake   = false;   // Flag fase dead-time (brake) antar arah
bool relaySuhuAktif = false;   // Hysteresis: lacak apakah dinamo sedang aktif karena suhu

// Cache state relay terakhir agar GPIO tidak ditulis berulang jika tidak berubah
bool lastCh1State = false;
bool lastCh2State = false;

// =====================================================
// OFFLINE QUEUE SYSTEM
// =====================================================
struct IoTData {
  float suhu;
  float berat_awal;
  float berat_hasil;
  float susut;
  uint32_t durasi;
  uint32_t sisa_durasi;
  bool heater_on;
  bool dinamo_on;
  String status;
};

const int MAX_QUEUE_SIZE = 60;
IoTData offlineQueue[MAX_QUEUE_SIZE];
int queueHead = 0;
int queueTail = 0;
int queueCount = 0;
uint32_t lastIotSyncTime = 0;
uint32_t IOT_SYNC_INTERVAL = 10000; 

// =====================================================
// FORWARD DECLARATION
// =====================================================
void renderCurrentScreen(bool force = false);
void taskHeaterControl();
void taskRelaySequence();
void taskLoadCell();
void taskTemp();
void stopProcessTimerAndRelay();
void startProcessTimerAndRelay();
bool postDataToAPI(IoTData data);
void enqueueOfflineData(IoTData data);
void sendImmediateIoTUpdate(String statusOverwrite);
void saveProcessState();
void loadProcessState();
void clearProcessState();
void taskFinishedReset();
void handlePendingCommand(JsonObject cmd);
void sendAckCommand(int commandId, const char* status, const char* details);
void tareScaleAndSave();

// =====================================================
// DATA SYNC & CONFIG MANAGEMENT
// =====================================================

void loadAppConfig() {
  prefs.begin("appCfg", true);
  HEATER_MIN_TEMP_C  = prefs.getFloat("minTemp", 25.0f);
  // Jika sebelumnya tersimpan default lama 40.0f di NVS, perbarui ke 25.0f
  if (HEATER_MIN_TEMP_C == 40.0f) {
    HEATER_MIN_TEMP_C = 25.0f;
  }
  HEATER_TRIP_TEMP_C = prefs.getFloat("maxTemp", 100.0f);
  countdownTotalSec  = prefs.getUInt("duration", 3600);
  IOT_SYNC_INTERVAL  = prefs.getUInt("interval", 10) * 1000; 
  countdownRemainSec = countdownTotalSec;
  prefs.end();
  Serial.printf("Config Ter-load - Min: %.1f C, Max: %.1f C, Durasi: %d dtk, Update DB API: %d ms\n", 
                HEATER_MIN_TEMP_C, HEATER_TRIP_TEMP_C, countdownTotalSec, IOT_SYNC_INTERVAL);
}

void saveAppConfig(float minTemp, float maxTemp, uint32_t duration, uint32_t intervalSec) {
  prefs.begin("appCfg", false);
  prefs.putFloat("minTemp", minTemp);
  prefs.putFloat("maxTemp", maxTemp);
  prefs.putUInt("duration", duration);
  prefs.putUInt("interval", intervalSec);
  prefs.end();
}

// =====================================================
// PROCESS STATE PERSISTENCE (NVS)
// =====================================================
void saveProcessState() {
  prefs.begin("proc", false);
  prefs.putUChar("state", (uint8_t)sysState);
  prefs.putFloat("bAwal", beratAwal);
  prefs.putFloat("bAkhir", beratAkhir);
  prefs.putUInt("cdRemain", countdownRemainSec);
  prefs.end();
  Serial.printf("[NVS] State=%d, bAwal=%.1f, bAkhir=%.1f, cdRemain=%d\n",
                sysState, beratAwal, beratAkhir, countdownRemainSec);
}

void loadProcessState() {
  prefs.begin("proc", true);
  uint8_t savedState = prefs.getUChar("state", (uint8_t)ST_IDLE);
  beratAwal = prefs.getFloat("bAwal", 0.0f);
  beratAkhir = prefs.getFloat("bAkhir", 0.0f);
  uint32_t savedRemain = prefs.getUInt("cdRemain", countdownTotalSec);
  prefs.end();

  if (savedState == (uint8_t)ST_PROCESS && savedRemain > 0) {
    sysState = ST_PROCESS;
    countdownRemainSec = savedRemain;
    countdownLastTick = millis();
    heaterInCooldown = false;
    heaterCooldownStart = 0;
    Serial.printf("[NVS] Restored ST_PROCESS, remain=%d s\n", savedRemain);
  } else if (savedState == (uint8_t)ST_READY_TO_START) {
    sysState = ST_READY_TO_START;
    Serial.println("[NVS] Restored ST_READY_TO_START");
  } else if (savedState == (uint8_t)ST_WEIGHT_OUTPUT) {
    sysState = ST_WEIGHT_OUTPUT;
    Serial.println("[NVS] Restored ST_WEIGHT_OUTPUT");
  } else {
    sysState = ST_IDLE;
    if (savedState != (uint8_t)ST_IDLE) clearProcessState();
  }
}

void clearProcessState() {
  prefs.begin("proc", false);
  prefs.clear();
  prefs.end();
  Serial.println("[NVS] Process state cleared");
}

void fetchAppConfig() {
  // Kompatibilitas Smart Green Composter: Konfigurasi batas suhu dan timer
  // disinkronkan secara otomatis dan dinamis via 'pending_command' (SET_TEMP_LIMIT / SET_TIMER)
  // yang disertakan oleh server pada respons /api/v1/devices/telemetry.
}

void enqueueOfflineData(IoTData data) {
  if (queueCount < MAX_QUEUE_SIZE) {
    offlineQueue[queueTail] = data;
    queueTail = (queueTail + 1) % MAX_QUEUE_SIZE;
    queueCount++;
  } else {
    // [BUG FIX] Queue penuh: geser head dulu (drop data terlama), baru tulis di tail
    queueHead = (queueHead + 1) % MAX_QUEUE_SIZE;
    offlineQueue[queueTail] = data;
    queueTail = (queueTail + 1) % MAX_QUEUE_SIZE;
    // queueCount tetap MAX_QUEUE_SIZE
  }
}

IoTData peekOfflineData() {
  return offlineQueue[queueHead];
}

void popOfflineData() {
  if (queueCount > 0) {
    queueHead = (queueHead + 1) % MAX_QUEUE_SIZE;
    queueCount--;
  }
}

bool getDinamoState() {
  // [BUG FIX] Gunakan variabel relaySuhuAktif agar status di API 
  // akurat dan sesuai dengan logika hysteresis fisik di relay.
  return relaySuhuAktif;
}

void sendAckCommand(int commandId, const char* status, const char* details) {
  if (WiFi.status() != WL_CONNECTED) return;

  httpClient.setTimeout(5000);
  httpClient.begin(netClient, serverUrlCommandAck);
  httpClient.addHeader("Content-Type", "application/json");
  httpClient.addHeader("X-Device-Key", deviceApiKey);

  DynamicJsonDocument doc(256);
  doc["command_id"] = commandId;
  doc["status"]     = status;
  doc["details"]    = details;

  String jsonPayload;
  serializeJson(doc, jsonPayload);

  Serial.printf("[CMD ACK] -> Mengirim konfirmasi cmd #%d: %s\n", commandId, jsonPayload.c_str());
  int code = httpClient.POST(jsonPayload);
  Serial.printf("[CMD ACK] <- Respon HTTP: %d\n", code);
  httpClient.end();
}

void handlePendingCommand(JsonObject cmd) {
  if (cmd.isNull()) return;

  int commandId = cmd["command_id"].as<int>();
  const char* type = cmd["type"].as<const char*>();
  JsonObject params = cmd["parameters"].as<JsonObject>();

  Serial.printf("\n[CMD RECEIVED] -> ID: %d, Type: %s\n", commandId, type ? type : "UNKNOWN");

  if (!type) {
    sendAckCommand(commandId, "failed", "Command type is missing");
    return;
  }

  if (strcmp(type, "POWER_ON") == 0) {
    if (params.containsKey("timer_minutes")) {
      uint32_t mins = params["timer_minutes"].as<uint32_t>();
      if (mins > 0) {
        countdownTotalSec = mins * 60;
        countdownRemainSec = countdownTotalSec;
      }
    }
    sysState = ST_PROCESS;
    startProcessTimerAndRelay();
    saveProcessState();
    renderCurrentScreen(true);
    sendAckCommand(commandId, "executed", "Komposter berhasil dimulai (POWER_ON)");
  }
  else if (strcmp(type, "POWER_OFF") == 0 || strcmp(type, "EMERGENCY_STOP") == 0) {
    stopProcessTimerAndRelay();
    sysState = ST_IDLE;
    isPaused = false;
    clearProcessState();
    renderCurrentScreen(true);
    sendAckCommand(commandId, "executed", strcmp(type, "EMERGENCY_STOP") == 0 ? "Emergency stop dieksekusi" : "Komposter dimatikan (POWER_OFF)");
  }
  else if (strcmp(type, "SET_TIMER") == 0) {
    if (params.containsKey("timer_minutes")) {
      uint32_t mins = params["timer_minutes"].as<uint32_t>();
      if (mins > 0) {
        countdownTotalSec = mins * 60;
        if (sysState != ST_PROCESS) {
          countdownRemainSec = countdownTotalSec;
        }
        saveAppConfig(HEATER_MIN_TEMP_C, HEATER_TRIP_TEMP_C, countdownTotalSec, IOT_SYNC_INTERVAL / 1000);
        renderCurrentScreen(true);
        sendAckCommand(commandId, "executed", "Timer durasi berhasil diperbarui");
      } else {
        sendAckCommand(commandId, "failed", "Nilai timer_minutes tidak valid");
      }
    } else {
      sendAckCommand(commandId, "failed", "Parameter timer_minutes tidak ditemukan");
    }
  }
  else if (strcmp(type, "SET_TEMP_LIMIT") == 0) {
    float minT = params.containsKey("min_temp") ? params["min_temp"].as<float>() : HEATER_MIN_TEMP_C;
    float maxT = params.containsKey("max_temp") ? params["max_temp"].as<float>() : HEATER_TRIP_TEMP_C;
    if (minT < maxT && maxT <= 70.0f) {
      HEATER_MIN_TEMP_C = minT;
      HEATER_TRIP_TEMP_C = maxT;
      saveAppConfig(HEATER_MIN_TEMP_C, HEATER_TRIP_TEMP_C, countdownTotalSec, IOT_SYNC_INTERVAL / 1000);
      renderCurrentScreen(true);
      sendAckCommand(commandId, "executed", "Batas suhu komposter berhasil diperbarui");
    } else {
      sendAckCommand(commandId, "failed", "Nilai batas suhu tidak valid (min >= max atau max > 70C)");
    }
  }
  else {
    Serial.printf("[CMD UNKNOWN] Tipe perintah tidak dikenali: %s\n", type);
    sendAckCommand(commandId, "failed", "Tipe perintah tidak didukung firmware");
  }
}

bool postDataToAPI(IoTData data) {
  // netClient sudah global untuk mencegah heap fragmentation
  // httpClient sudah global
  httpClient.setTimeout(5000); 
  httpClient.begin(netClient, serverUrlTelemetry);
  httpClient.addHeader("Content-Type", "application/json");
  httpClient.addHeader("X-Device-Key", deviceApiKey);
  
  DynamicJsonDocument doc(768);
  doc["temperature"]        = isnan(data.suhu) ? 0.0f : data.suhu;
  // Gunakan data berat aktif (berat_awal saat proses/ready, atau berat timbangan aktual)
  float activeWeight = (data.berat_awal > 0.0f) ? data.berat_awal : data.berat_hasil;
  doc["weight"]             = (activeWeight < 0.0f || isnan(activeWeight)) ? 0.0f : activeWeight;
  doc["motor_state"]        = data.dinamo_on;
  doc["heater_state"]       = data.heater_on;
  doc["timer_remaining_sec"] = data.sisa_durasi;

  JsonObject sensorStatus = doc.createNestedObject("sensor_status");
  sensorStatus["thermocouple"] = (lastValidTempMs > 0 && millis() - lastValidTempMs < 10000) ? "OK" : "FAULT";
  sensorStatus["load_cell"]    = scaleReady ? "OK" : "NOT_READY";
  sensorStatus["relay"]        = "OK";
  sensorStatus["rtc"]          = rtcOK ? "OK" : "FAULT";
  sensorStatus["system_state"] = data.status;
  
  String jsonPayload;
  serializeJson(doc, jsonPayload);
  
  Serial.println("\n[API] -> Mengirim Telemetri ke Smart Green Composter:");
  Serial.println(jsonPayload);
  
  int httpResponseCode = httpClient.POST(jsonPayload);
  bool success = (httpResponseCode >= 200 && httpResponseCode < 300);

  if (success) {
    String responseString = httpClient.getString();
    Serial.printf("[API] <- Respon Sukses (%d): %s\n", httpResponseCode, responseString.c_str());

    DynamicJsonDocument respDoc(1024);
    DeserializationError err = deserializeJson(respDoc, responseString);
    if (!err) {
      if (!respDoc["pending_command"].isNull()) {
        JsonObject cmdObj = respDoc["pending_command"].as<JsonObject>();
        handlePendingCommand(cmdObj);
      }
    } else {
      Serial.printf("[API] JSON Deserialization error: %s\n", err.c_str());
    }
  } else {
    Serial.printf("[API] <- Respon Gagal HTTP: %d\n", httpResponseCode);
  }

  httpClient.end();
  return success;
}

void sendImmediateIoTUpdate(String statusOverwrite) {
  IoTData currentData;
  currentData.suhu = isnan(tempFiltered) ? 0.0f : tempFiltered;
  currentData.berat_awal = beratAwal;
  currentData.berat_hasil = beratAkhir;
  
  float kalkulasiSusut = beratAwal - beratAkhir;
  currentData.susut = (kalkulasiSusut > 0) ? kalkulasiSusut : 0.0f;
  
  currentData.durasi = countdownTotalSec;
  currentData.sisa_durasi = countdownRemainSec;
  currentData.heater_on = (digitalRead(SSR_HEATER) == SSR_ON);
  currentData.dinamo_on = getDinamoState();
  currentData.status = statusOverwrite;

  if (WiFi.status() == WL_CONNECTED) {
    if (!postDataToAPI(currentData)) enqueueOfflineData(currentData);
  } else {
    enqueueOfflineData(currentData);
  }
}

void taskIoTSync() {
  if (sysState != ST_PROCESS || isPaused) return;

  if (millis() - lastIotSyncTime < IOT_SYNC_INTERVAL) return;
  lastIotSyncTime = millis();

  IoTData currentData;
  currentData.suhu = isnan(tempFiltered) ? 0.0f : tempFiltered;
  currentData.berat_awal = beratAwal;
  currentData.berat_hasil = 0.0f; 
  currentData.susut = 0.0f;
  currentData.durasi = countdownTotalSec;
  currentData.sisa_durasi = countdownRemainSec;
  currentData.heater_on = (digitalRead(SSR_HEATER) == SSR_ON);
  currentData.dinamo_on = getDinamoState(); 
  currentData.status = "Proses Berjalan"; 

  if (WiFi.status() == WL_CONNECTED) {
    // [BUG FIX] Pastikan data saat ini dikirim atau masuk antrean
    if (!postDataToAPI(currentData)) {
      enqueueOfflineData(currentData);
    } else {
      // Jika berhasil kirim data current, coba kuras 1 data lama dari queue (jika ada)
      // Ini akan membuat queue berkurang 1 per siklus IOT_SYNC_INTERVAL tanpa memblokir sistem
      if (queueCount > 0) {
        IoTData queuedData = peekOfflineData();
        if (postDataToAPI(queuedData)) popOfflineData();
      }
    }
  } else {
    enqueueOfflineData(currentData);
  }
}

// =====================================================
// THEME
// =====================================================
void applyTheme() {
  if (darkMode) {
    COL_BG       = TFT_BLACK;
    COL_PANEL    = 0x1082;
    COL_TEXT     = TFT_WHITE;
    COL_MUTED    = TFT_LIGHTGREY;
    COL_ACCENT   = TFT_CYAN;
    COL_WARN     = TFT_RED;
    COL_OK       = TFT_GREEN;
    COL_BTN      = 0x31A6;
    COL_BTN_TEXT = TFT_WHITE;
  } else {
    COL_BG       = TFT_WHITE;
    COL_PANEL    = 0xE71C;
    COL_TEXT     = TFT_BLACK;
    COL_MUTED    = TFT_DARKGREY;
    COL_ACCENT   = TFT_BLUE;
    COL_WARN     = TFT_ORANGE;
    COL_OK       = TFT_DARKGREEN;
    COL_BTN      = TFT_LIGHTGREY;
    COL_BTN_TEXT = TFT_BLACK;
  }
}

// =====================================================
// HELPERS
// =====================================================
bool inButton(uint16_t x, uint16_t y, const Button &b) {
  return x >= b.x && x <= (b.x + b.w) && y >= b.y && y <= (b.y + b.h);
}

String twoDigit(int v) {
  return (v < 10) ? "0" + String(v) : String(v);
}

String formatCountdown(uint32_t sec) {
  uint32_t h = sec / 3600;
  uint32_t m = (sec % 3600) / 60;
  uint32_t s = sec % 60;
  return twoDigit(h) + ":" + twoDigit(m) + ":" + twoDigit(s);
}

String formatWeightAuto(float gram) {
  if (isnan(gram) || gram < 0) return "--";
  if (gram < 1000.0f) {
    return String((int)round(gram)) + " g";
  }
  return String(gram / 1000.0f, 2) + " kg";
}

bool loadScaleOffset() {
  prefs.begin("scale", true);
  bool ok = prefs.isKey("offset");
  if (ok) scaleOffset = prefs.getLong("offset", 0);
  prefs.end();
  scaleOffsetStored = ok;
  return ok;
}

void saveScaleOffset(long offset) {
  prefs.begin("scale", false);
  prefs.putLong("offset", offset);
  prefs.end();
  scaleOffset = offset;
  scaleOffsetStored = true;
}

void tareScaleAndSave(uint8_t times = 20) {
  if (!scaleReady) return;
  scale.tare(times);
  delay(300);
  long off = scale.get_offset();
  saveScaleOffset(off);
  weightFilteredGrams = 0.0f;
  lastShownWeight = -9999.0f;
}

void setRelay(bool ch1On, bool ch2On) {
  // [BUG FIX #3] Hanya tulis GPIO jika state berubah (cegah penulisan berulang)
  if (ch1On != lastCh1State) { digitalWrite(RELAY_CH1, ch1On ? RELAY_ON : RELAY_OFF); lastCh1State = ch1On; }
  if (ch2On != lastCh2State) { digitalWrite(RELAY_CH2, ch2On ? RELAY_ON : RELAY_OFF); lastCh2State = ch2On; }
}

void stopRelaySequence() {
  setRelay(false, false);
}

void taskRelaySequence() {
  if (sysState != ST_PROCESS || isPaused) {
    setRelay(false, false);
    relayActiveCh1 = true;
    relayInBrake   = false;
    relaySuhuAktif = false;
    relayStepStartMs = millis();
    return;
  }

  // [BUG FIX #2] Hysteresis suhu: nyala saat >= MIN, mati saat < (MIN - HYST)
  // Mencegah relay chattering saat suhu osilasi di sekitar threshold
  if (!relaySuhuAktif) {
    // Belum aktif: baru aktifkan jika suhu >= HEATER_MIN_TEMP_C
    if (isnan(tempFiltered) || tempFiltered < HEATER_MIN_TEMP_C) {
      setRelay(false, false);
      relayInBrake = false;
      relayStepStartMs = millis();
      Serial.printf("[RELAY] Standby - suhu %.1f C < min %.1f C\n", tempFiltered, HEATER_MIN_TEMP_C);
      return;
    }
    relaySuhuAktif = true; // suhu tercapai, dinamo boleh aktif
    relayActiveCh1 = true;
    relayInBrake   = false;
    relayStepStartMs = millis();
    Serial.printf("[RELAY] Dinamo aktif - suhu %.1f C >= %.1f C\n", tempFiltered, HEATER_MIN_TEMP_C);
  } else {
    // Sudah aktif: matikan hanya jika suhu turun melewati (MIN - HYST)
    float offThreshold = HEATER_MIN_TEMP_C - RELAY_TEMP_HYST;
    if (isnan(tempFiltered) || tempFiltered < offThreshold) {
      setRelay(false, false);
      relayActiveCh1 = true;
      relayInBrake   = false;
      relaySuhuAktif = false;
      relayStepStartMs = millis();
      Serial.printf("[RELAY] Dinamo off - suhu %.1f C < threshold %.1f C\n", tempFiltered, offThreshold);
      return;
    }
  }

  uint32_t now = millis();

  // [BUG FIX #1] Fase brake (dead-time) saat ganti arah
  // Kedua relay OFF selama RELAY_BRAKE_MS sebelum aktifkan arah berikutnya
  if (relayInBrake) {
    setRelay(false, false);
    if (now - relayStepStartMs >= RELAY_BRAKE_MS) {
      relayInBrake     = false;
      relayStepStartMs = now; // mulai timer arah baru
      Serial.printf("[RELAY] Brake selesai, aktifkan %s\n", relayActiveCh1 ? "CH1 (kanan)" : "CH2 (kiri)");
    }
    return;
  }

  // Aktifkan arah sesuai giliran
  if (relayActiveCh1) setRelay(true, false);
  else                setRelay(false, true);

  // Cek apakah waktunya ganti arah
  uint32_t waitTime = relayActiveCh1 ? RELAY_RIGHT_MS : RELAY_LEFT_MS;
  if (now - relayStepStartMs >= waitTime) {
    Serial.printf("[RELAY] Ganti arah: %s -> brake\n", relayActiveCh1 ? "CH1->CH2" : "CH2->CH1");
    setRelay(false, false);      // matikan relay aktif
    relayActiveCh1   = !relayActiveCh1; // siapkan arah berikutnya
    relayInBrake     = true;             // masuk fase brake
    relayStepStartMs = now;              // mulai timer brake
  }
}

// =====================================================
// MANAJEMEN START & STOP PROSES
// =====================================================
void startProcessTimerAndRelay() {
  countdownRemainSec = countdownTotalSec;
  countdownLastTick = millis();
  heaterInCooldown = false;
  heaterCooldownStart = 0;
  taskTemp();
}

void stopProcessTimerAndRelay() {
  digitalWrite(SSR_HEATER, SSR_OFF);
  heaterInCooldown = false;
  heaterCooldownStart = 0;
  stopRelaySequence();
}

// =====================================================
// WIFI / RTC
// =====================================================
const char* DEFAULT_WIFI_SSID = "moto g45";
const char* DEFAULT_WIFI_PASS = "4321";

String loadSSID() { 
  prefs.begin("wifi", true); 
  String s = prefs.getString("ssid", DEFAULT_WIFI_SSID); 
  prefs.end(); 
  if (s.length() == 0) s = DEFAULT_WIFI_SSID;
  return s; 
}

String loadPASS() { 
  prefs.begin("wifi", true); 
  String s = prefs.getString("pass", DEFAULT_WIFI_PASS); 
  prefs.end(); 
  if (s.length() == 0) s = DEFAULT_WIFI_PASS;
  return s; 
}

void saveWiFiCreds(const String &ssid, const String &pass) { 
  prefs.begin("wifi", false); 
  prefs.putString("ssid", ssid); 
  prefs.putString("pass", pass); 
  prefs.end(); 
}

bool syncRTCFromNTP() {
  if (!rtcOK || WiFi.status() != WL_CONNECTED) return false;
  configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET_SEC, NTP_SERVER_1, NTP_SERVER_2);
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 10000)) return false;
  rtc.adjust(DateTime(timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday, timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec));
  return true;
}

void connectSavedWiFi() {
  String ssid = loadSSID();
  String pass = loadPASS();
  WiFi.disconnect(true, true);
  delay(300);
  WiFi.mode(WIFI_STA);
  delay(200);
  WiFi.setAutoReconnect(true);
  if (ssid.length() > 0) {
    Serial.printf("[WIFI] Menghubungkan ke SSID: %s\n", ssid.c_str());
    WiFi.begin(ssid.c_str(), pass.c_str());
  }
}

void connectToWiFi(const String &ssid, const String &pass) {
  WiFi.disconnect(true, true);
  delay(300);
  WiFi.mode(WIFI_STA);
  delay(200);
  WiFi.begin(ssid.c_str(), pass.c_str());
}

String wifiQrPayload() { return "WIFI:T:WPA;S:" + setupApSsid + ";P:" + setupApPass + ";;"; }

void handlePortalRoot() {
  String html = "<!doctype html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'><title>Setup WiFi ESP32</title><style>body{font-family:Arial,sans-serif;background:#111;color:#fff;margin:0;padding:20px}.box{max-width:360px;margin:auto;background:#1b1b1b;padding:20px;border-radius:14px}input,button{width:100%;padding:14px;margin-top:12px;border-radius:10px;border:none;font-size:16px;box-sizing:border-box}input{background:#2a2a2a;color:#fff}button{background:#00c8d7;color:#000;font-weight:bold}small{color:#bbb}</style></head><body><div class='box'><h2>Konfigurasi WiFi</h2><small>Masukkan SSID dan password WiFi baru untuk ESP32.</small><form action='/save' method='POST'><input name='ssid' type='text' placeholder='SSID'><input name='pass' type='password' placeholder='Password'><button type='submit'>Simpan</button></form></div></body></html>";
  server.send(200, "text/html", html);
}

void handlePortalSave() {
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  if (ssid.length() == 0) { server.send(400, "text/html", "<h3>SSID wajib diisi</h3>"); return; }
  saveWiFiCreds(ssid, pass);
  server.send(200, "text/html", "<!doctype html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'><title>Tersimpan</title></head><body style='font-family:Arial;background:#111;color:#fff;padding:20px'><h3>Tersimpan</h3><p>ESP32 akan berpindah ke WiFi baru dan kembali ke dashboard.</p></body></html>");
  reconnectPending = true;
  portalEnteredMs = millis();
}

void startConfigPortal() {
  WiFi.disconnect(true, true);
  delay(300);
  WiFi.mode(WIFI_AP);
  delay(200);
  WiFi.softAPdisconnect(true);
  WiFi.softAPConfig(apIP, apGW, apSN);
  WiFi.softAP(setupApSsid.c_str(), setupApPass.c_str());
  dnsServer.start(53, "*", apIP);
  server.on("/", HTTP_GET, handlePortalRoot);
  server.on("/generate_204", HTTP_GET, handlePortalRoot);
  server.on("/fwlink", HTTP_GET, handlePortalRoot);
  server.on("/save", HTTP_POST, handlePortalSave);
  server.onNotFound(handlePortalRoot);
  server.begin();
  wifiPortalActive = true;
  reconnectPending = false;
  portalEnteredMs = millis();
}

void stopConfigPortal() {
  dnsServer.stop();
  server.stop();
  WiFi.softAPdisconnect(true);
  wifiPortalActive = false;
}

void servicePortal() {
  if (!wifiPortalActive) return;
  dnsServer.processNextRequest();
  server.handleClient();
  if (reconnectPending && millis() - portalEnteredMs > 1500) {
    String ssid = loadSSID();
    String pass = loadPASS();
    stopConfigPortal();
    connectToWiFi(ssid, pass);
    reconnectPending = false;
    rtcSyncedThisSession = false;
    screenState = SCR_DASH1;
    renderCurrentScreen(true);
  }
}

// =====================================================
// DRAW HELPERS
// =====================================================
void drawWifiIconOnly(bool connected) {
  tft.fillRect(398, 0, 82, 32, COL_BG);
  uint16_t c = connected ? COL_OK : COL_MUTED;
  int x = 448; int y = 14;
  tft.drawCircle(x, y, 2, c);
  tft.drawArc(x, y, 10, 8, 210, 330, c, COL_BG);
  tft.drawArc(x, y, 16, 14, 220, 320, c, COL_BG);
  tft.drawArc(x, y, 22, 20, 230, 310, c, COL_BG);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(c, COL_BG);
  tft.setTextFont(1);
  tft.drawString(connected ? "ON" : "OFF", 474, 24);
  tft.setTextDatum(TL_DATUM);
}

void drawDateOnly() {
  tft.fillRect(0, 0, 180, 32, COL_BG);
  tft.setTextColor(COL_MUTED, COL_BG);
  tft.setTextFont(2);
  tft.setTextDatum(TL_DATUM);
  tft.drawString(dateBuf, 12, 8);
}

void drawTimeOnly() {
  tft.fillRect(180, 0, 218, 32, COL_BG);
  tft.setTextColor(COL_TEXT, COL_BG);
  tft.setTextFont(2);
  tft.setTextDatum(TC_DATUM);
  tft.drawString(timeBuf, 240, 8);
  tft.setTextDatum(TL_DATUM);
}

void drawStatusBarStatic() {
  tft.fillRect(0, 0, 480, 32, COL_BG);
  drawDateOnly();
  drawTimeOnly();
  drawWifiIconOnly(WiFi.status() == WL_CONNECTED);
  strncpy(lastDateDrawn, dateBuf, sizeof(lastDateDrawn));
  strncpy(lastTimeDrawn, timeBuf, sizeof(lastTimeDrawn));
  snprintf(lastWifiDrawn, sizeof(lastWifiDrawn), "%s", WiFi.status() == WL_CONNECTED ? "ON" : "OFF");
}

void drawNavButtonsDash1() {
  tft.fillRoundRect(btnNext.x, btnNext.y, btnNext.w, btnNext.h, 8, COL_BTN);
  tft.drawRoundRect(btnNext.x, btnNext.y, btnNext.w, btnNext.h, 8, COL_ACCENT);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_BTN_TEXT, COL_BTN);
  tft.setTextFont(4);
  tft.drawString(">", btnNext.x + btnNext.w / 2, btnNext.y + btnNext.h / 2);
  tft.setTextDatum(TL_DATUM);
}

void drawNavButtonsDash2() {
  tft.fillRoundRect(btnPrev.x, btnPrev.y, btnPrev.w, btnPrev.h, 8, COL_BTN);
  tft.drawRoundRect(btnPrev.x, btnPrev.y, btnPrev.w, btnPrev.h, 8, COL_ACCENT);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_BTN_TEXT, COL_BTN);
  tft.setTextFont(4);
  tft.drawString("<", btnPrev.x + btnPrev.w / 2, btnPrev.y + btnPrev.h / 2);
  tft.setTextDatum(TL_DATUM);
}

void drawStartButton() {
  uint16_t fill = COL_BTN;
  uint16_t txt = COL_BTN_TEXT;
  String label = "";

  switch(sysState) {
    case ST_IDLE:          label = "TIMBANG AWAL"; fill = COL_BTN; break;
    case ST_WEIGHT_INPUT:  label = "SIMPAN AWAL"; fill = COL_ACCENT; txt = COL_BG; break;
    case ST_READY_TO_START:label = "START PROSES"; fill = COL_OK; txt = COL_BG; break; 
    case ST_PROCESS:       label = "STOP"; fill = COL_WARN; txt = TFT_BLACK; break;
    case ST_WEIGHT_OUTPUT: label = "KIRIM HASIL"; fill = COL_OK; txt = COL_BG; break;
    case ST_FINISHED:      label = "SELESAI"; fill = COL_BTN; break;
  }

  tft.fillRoundRect(btnStart.x, btnStart.y, btnStart.w, btnStart.h, 16, fill);
  tft.drawRoundRect(btnStart.x, btnStart.y, btnStart.w, btnStart.h, 16, COL_ACCENT);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(txt, fill);
  
  if(sysState == ST_READY_TO_START) tft.setTextFont(2); // Menyesuaikan ukuran text biar pas
  else if(sysState == ST_PROCESS) tft.setTextFont(4); 
  else tft.setTextFont(2); 

  tft.drawString(label, btnStart.x + btnStart.w / 2, btnStart.y + btnStart.h / 2);
  tft.setTextDatum(TL_DATUM);
}

void drawRefreshButton() {
  uint16_t fill = COL_BTN;
  uint16_t txt = COL_BTN_TEXT;
  String label = "REFRESH";

  if (sysState == ST_PROCESS) {
    if (isPaused) {
      fill = COL_OK;
      txt = COL_BG;
      label = "LANJUT";
    } else {
      fill = COL_WARN;
      txt = TFT_BLACK;
      label = "JEDA";
    }
  }

  tft.fillRoundRect(btnRefresh.x, btnRefresh.y, btnRefresh.w, btnRefresh.h, 8, fill);
  tft.drawRoundRect(btnRefresh.x, btnRefresh.y, btnRefresh.w, btnRefresh.h, 8, COL_ACCENT);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(txt, fill);
  tft.setTextFont(2);
  tft.drawString(label, btnRefresh.x + btnRefresh.w / 2, btnRefresh.y + btnRefresh.h / 2);
  tft.setTextDatum(TL_DATUM);
}

void drawTempCard(bool force = true) {
  if (!force && sysState != ST_PROCESS && lastShownTemp == -9999.0f) return;

  tft.fillRoundRect(160, 76, 250, 92, 14, COL_PANEL);
  tft.drawRoundRect(160, 76, 250, 92, 14, COL_ACCENT);
  tft.setTextColor(COL_MUTED, COL_PANEL);
  tft.setTextFont(2);
  tft.drawString("Suhu", 176, 88);
  tft.setTextColor((sysState == ST_PROCESS) ? COL_OK : COL_MUTED, COL_PANEL);
  tft.setTextFont(6);

  String s = (sysState == ST_PROCESS) && !isnan(tempC) ? String(tempC, 1) + " C" : "--.- C";
  tft.drawString(s, 176, 110);
}

void drawCountdownCard(bool force = true) {
  String s = (sysState == ST_PROCESS) ? formatCountdown(countdownRemainSec) : "--:--:--";
  if (!force && s == String(lastCountdownDrawn) && !isPaused) return;

  tft.fillRoundRect(160, 184, 250, 72, 14, COL_PANEL);
  tft.drawRoundRect(160, 184, 250, 72, 14, COL_ACCENT);
  tft.setTextColor(COL_MUTED, COL_PANEL);
  tft.setTextFont(2);
  tft.drawString("Countdown", 176, 196);
  tft.setTextColor(COL_TEXT, COL_PANEL);
  tft.setTextFont(4);

  if (isPaused && sysState == ST_PROCESS) {
    if (pauseBlinkOn) {
      tft.setTextColor(COL_WARN, COL_PANEL);
      tft.drawString("PAUSED", 176, 218);
    } else {
      tft.drawString(s, 176, 218);
    }
  } else {
    tft.drawString(s, 176, 218);
  }

  if (!isPaused) {
    strncpy(lastCountdownDrawn, s.c_str(), sizeof(lastCountdownDrawn));
  } else {
    lastCountdownDrawn[0] = '\0';
  }
}

void drawWeightCard() {
  tft.fillRoundRect(160, 262, 250, 46, 12, COL_PANEL);
  tft.drawRoundRect(160, 262, 250, 46, 12, COL_ACCENT);
  tft.setTextColor(COL_MUTED, COL_PANEL);
  tft.setTextFont(2);
  
  String label = "Berat";
  if (sysState == ST_PROCESS || sysState == ST_READY_TO_START) label = "Berat Awal (Terkunci)";
  else if (sysState == ST_WEIGHT_OUTPUT) label = "Berat Akhir";
  tft.drawString(label, 176, 274);
  
  tft.setTextColor(COL_TEXT, COL_PANEL);
  
  float displayWeight = 0.0f;
  if (sysState == ST_WEIGHT_INPUT || sysState == ST_WEIGHT_OUTPUT) {
    displayWeight = weightFilteredGrams;
  } else if (sysState == ST_PROCESS || sysState == ST_READY_TO_START) {
    displayWeight = beratAwal;
  }
  
  String wStr = (sysState == ST_IDLE) ? "0.00 kg" : formatWeightAuto(displayWeight);
  tft.drawString(wStr, 250, 274);
  lastShownWeight = displayWeight;
}

void drawWifiQrScreen() {
  tft.fillScreen(COL_BG);

  // --- Judul (atas tengah) ---
  tft.setTextColor(COL_TEXT, COL_BG);
  tft.setTextFont(4);
  tft.setTextDatum(TC_DATUM);
  tft.drawString("Setup WiFi", 240, 6);

  // ===================================================
  // KIRI: QR Code 200x200 mulai (10, 38)
  // ===================================================
  const int16_t qrX = 10, qrY = 38, qrSize = 200;
  const int16_t qrPad = 5;
  tft.fillRect(qrX, qrY, qrSize, qrSize, TFT_WHITE);
  tft.drawRect(qrX, qrY, qrSize, qrSize, COL_ACCENT);
  tft.drawRect(qrX+1, qrY+1, qrSize-2, qrSize-2, COL_ACCENT);

  tft.setViewport(qrX + qrPad, qrY + qrPad, qrSize - qrPad*2, qrSize - qrPad*2);
  qrcode.QRcodeDisplay::init(qrSize - qrPad*2, qrSize - qrPad*2); // Panggil langsung fungsi dari class induk untuk bypass name-hiding
  qrcode.create(wifiQrPayload().c_str());
  tft.resetViewport();

  // ===================================================
  // KANAN: Panduan langkah + Info WiFi (x mulai 225)
  // ===================================================
  const int16_t rx = 225;
  int16_t ry = 38;

  // Sub-judul "Cara Sambung:"
  tft.setTextDatum(TL_DATUM);
  tft.setTextFont(2);
  tft.setTextColor(COL_ACCENT, COL_BG);
  tft.drawString("Cara Sambung:", rx, ry);
  ry += 20;

  // Langkah panduan
  tft.setTextColor(COL_TEXT, COL_BG);
  tft.drawString("1. Scan QR di samping", rx, ry); ry += 20;
  tft.drawString("2. Join AP: " + setupApSsid, rx, ry); ry += 20;
  tft.drawString("3. Buka browser", rx, ry); ry += 20;
  tft.drawString("   -> 192.168.4.1", rx, ry); ry += 20;
  tft.drawString("4. Isi WiFi & Simpan", rx, ry); ry += 30;

  // Garis pemisah tipis
  tft.drawFastHLine(rx, ry, 245, COL_ACCENT); ry += 8;

  // Info WiFi detail
  tft.setTextColor(COL_MUTED, COL_BG);
  tft.drawString("SSID : " + setupApSsid, rx, ry); ry += 18;
  tft.drawString("PASS : " + setupApPass, rx, ry); ry += 18;
  tft.drawString("IP   : 192.168.4.1", rx, ry);

  // ===================================================
  // Tombol Kembali (posisi tetap, kiri bawah)
  // ===================================================
  tft.fillRoundRect(btnBack.x, btnBack.y, btnBack.w, btnBack.h, 8, COL_BTN);
  tft.drawRoundRect(btnBack.x, btnBack.y, btnBack.w, btnBack.h, 8, COL_ACCENT);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_BTN_TEXT, COL_BTN);
  tft.setTextFont(2);
  tft.drawString("Kembali", btnBack.x + btnBack.w / 2, btnBack.y + btnBack.h / 2);
  tft.setTextDatum(TL_DATUM);
}

void drawDash1() {
  tft.fillScreen(COL_BG);
  drawStatusBarStatic();
  drawStartButton();
  drawRefreshButton(); 
  drawTempCard(true);
  drawCountdownCard(true);
  drawWeightCard();
  drawNavButtonsDash1();
}

void drawDash2() {
  tft.fillScreen(COL_BG);
  drawStatusBarStatic();
  tft.setTextColor(COL_TEXT, COL_BG);
  tft.setTextFont(4);
  tft.setTextDatum(MC_DATUM);
  tft.drawString("Setting", 240, 52); 
  tft.fillRoundRect(btnWifiCfg.x, btnWifiCfg.y, btnWifiCfg.w, btnWifiCfg.h, 12, COL_BTN);
  tft.drawRoundRect(btnWifiCfg.x, btnWifiCfg.y, btnWifiCfg.w, btnWifiCfg.h, 12, COL_ACCENT);
  tft.setTextColor(COL_BTN_TEXT, COL_BTN);
  tft.setTextFont(2);
  tft.drawString("Ubah Konfigurasi WiFi", btnWifiCfg.x + btnWifiCfg.w / 2, btnWifiCfg.y + btnWifiCfg.h / 2);
  tft.setTextColor(COL_MUTED, COL_BG);
  tft.drawString("Masuk ke QR Setup WiFi dari tombol di atas.", btnWifiCfg.x + btnWifiCfg.w / 2, btnWifiCfg.y + btnWifiCfg.h + 16);
  tft.fillRoundRect(btnTare.x, btnTare.y, btnTare.w, btnTare.h, 12, COL_BTN);
  tft.drawRoundRect(btnTare.x, btnTare.y, btnTare.w, btnTare.h, 12, COL_ACCENT);
  tft.setTextColor(COL_BTN_TEXT, COL_BTN);
  tft.drawString("Tare Dandang Kosong", btnTare.x + btnTare.w / 2, btnTare.y + btnTare.h / 2);
  tft.setTextColor(COL_MUTED, COL_BG);
  tft.drawString("Kosongkan dandang, lalu tekan untuk reset beban ke 0 Kg.", btnTare.x + btnTare.w / 2, btnTare.y + btnTare.h + 16);
  drawNavButtonsDash2();
  tft.setTextDatum(TL_DATUM);
}

// =====================================================
// BOOT LOGO
// =====================================================
void drawLogoScreen1() {
  tft.fillScreen(COL_BG);
  tft.setTextColor(COL_TEXT, COL_BG);
  tft.setTextFont(2);
  tft.setTextDatum(MC_DATUM);

  // --- Hanya menampilkan Logo SMKN 4 Bogor (posisi tengah: X=170, Y=70) ---
  tft.pushImage(170, 70, LOGO2_W, LOGO2_H, logo2);

  // --- Opsi sebelumnya (2 Logo berdampingan): ---
  // tft.pushImage(70, 90, LOGO1_W, LOGO1_H, logo1);
  // tft.pushImage(290, 90, LOGO2_W, LOGO2_H, logo2);

  tft.drawString("Booting...", 240, 250);
  tft.setTextDatum(TL_DATUM);
}

// --- Layar Booting ke-2 (Logo Tekom) dikomentari jika hanya menggunakan 1 logo ---
/*
void drawLogoScreen2() {
  tft.fillScreen(COL_BG);
  tft.pushImage(170, 70, LOGO3_W, LOGO3_H, logo3);
  tft.setTextColor(COL_TEXT, COL_BG);
  tft.setTextFont(2);
  tft.setTextDatum(MC_DATUM);
  tft.drawString("Memulai sistem...", 240, 260);
  tft.setTextDatum(TL_DATUM);
}
*/

void runBootSequence() {
  static bool drawn1 = false;
  // static bool drawn2 = false;
  if (screenState == SCR_BOOT1) {
    if (!drawn1) { drawLogoScreen1(); drawn1 = true; /* drawn2 = false; */ }

    // Langsung menuju ke Dashboard setelah 2 detik:
    if (millis() - screenStartMs >= 2000) { screenState = SCR_DASH1; screenStartMs = millis(); renderCurrentScreen(true); }

    // Jika ingin beralih ke SCR_BOOT2 (layar boot ke-2) lagi di kemudian hari:
    // if (millis() - screenStartMs >= 2000) { screenState = SCR_BOOT2; screenStartMs = millis(); }
  }
  /*
  else if (screenState == SCR_BOOT2) {
    if (!drawn2) { drawLogoScreen2(); drawn2 = true; drawn1 = false; }
    if (millis() - screenStartMs >= 2000) { screenState = SCR_DASH1; screenStartMs = millis(); renderCurrentScreen(true); }
  }
  */
}

// =====================================================
// RENDER SCREEN
// =====================================================
void renderCurrentScreen(bool force) {
  static ScreenState last = SCR_BOOT1;
  if (force || screenState != last) {
    if (screenState == SCR_DASH1) drawDash1();
    else if (screenState == SCR_DASH2) drawDash2();
    else if (screenState == SCR_WIFI_QR) drawWifiQrScreen();

    last = screenState;
    lastShownTemp = -9999.0f;
    lastShownWeight = -9999.0f;
    lastCountdownDrawn[0] = '\0';
    lastDateDrawn[0] = '\0';
    lastTimeDrawn[0] = '\0';
    lastWifiDrawn[0] = '\0';
  }
}

// =====================================================
// TOUCH
// =====================================================
void handleTap(uint16_t x, uint16_t y) {
  if (screenState == SCR_DASH1) {
    if (inButton(x, y, btnStart)) {
      if (sysState == ST_IDLE) {
        if (!scaleReady) {
          Serial.println("[WARN] Load cell tidak siap!");
          return;
        }
        sysState = ST_WEIGHT_INPUT;
        beratAwal = 0.0f;
        beratAkhir = 0.0f;
        // [BUG FIX #3] Reset filter agar tidak terracuni nilai sesi sebelumnya
        weightFilteredGrams = 0.0f;
        lastShownWeight = -9999.0f;
      } 
      else if (sysState == ST_WEIGHT_INPUT) {
        beratAwal = weightFilteredGrams;
        sysState = ST_READY_TO_START;
        saveProcessState();
        sendImmediateIoTUpdate("Bahan Ditimbang");
      } 
      else if (sysState == ST_READY_TO_START) {
        sysState = ST_PROCESS;
        startProcessTimerAndRelay();
        saveProcessState();
        sendImmediateIoTUpdate("Mulai Proses");
      }
      else if (sysState == ST_PROCESS) {
        stopProcessTimerAndRelay();
        sysState = ST_IDLE;
        isPaused = false;
        clearProcessState();
        sendImmediateIoTUpdate("Dibatalkan");
      } 
      else if (sysState == ST_WEIGHT_OUTPUT) {
        beratAkhir = weightFilteredGrams;
        sysState = ST_FINISHED;
        saveProcessState();
        sendImmediateIoTUpdate("Selesai");
        finishedAtMs = millis();
      }
      renderCurrentScreen(true);
    }
    else if (inButton(x, y, btnRefresh)) {
      if (sysState == ST_PROCESS) {
        isPaused = !isPaused;
        if (isPaused) {
          sendImmediateIoTUpdate("Dijeda");
        } else {
          countdownLastTick = millis();
          sendImmediateIoTUpdate("Proses Berjalan");
        }
        drawRefreshButton();
        drawCountdownCard(true);
      } else {
        tft.fillRoundRect(btnRefresh.x, btnRefresh.y, btnRefresh.w, btnRefresh.h, 8, COL_ACCENT);
        tft.setTextColor(COL_BG, COL_ACCENT);
        tft.setTextFont(2);
        tft.setTextDatum(MC_DATUM);
        tft.drawString("SYNCING...", btnRefresh.x + btnRefresh.w / 2, btnRefresh.y + btnRefresh.h / 2);
        tft.setTextDatum(TL_DATUM);
        fetchAppConfig(); 
        tft.fillRect(btnRefresh.x - 2, btnRefresh.y - 2, btnRefresh.w + 4, btnRefresh.h + 4, COL_BG); 
        drawRefreshButton();
        drawCountdownCard(true); 
      }
    }
    else if (inButton(x, y, btnNext)) {
      screenState = SCR_DASH2;
      renderCurrentScreen(true);
    }
  }
  else if (screenState == SCR_DASH2) {
    if (inButton(x, y, btnWifiCfg)) { startConfigPortal(); screenState = SCR_WIFI_QR; renderCurrentScreen(true); }
    else if (inButton(x, y, btnTare)) {
      if (sysState != ST_PROCESS) { tareScaleAndSave(); renderCurrentScreen(true); }
    }
    else if (inButton(x, y, btnPrev)) { screenState = SCR_DASH1; renderCurrentScreen(true); }
  }
  else if (screenState == SCR_WIFI_QR) {
    if (inButton(x, y, btnBack)) { stopConfigPortal(); connectSavedWiFi(); screenState = SCR_DASH2; renderCurrentScreen(true); }
  }
}

void taskTouch() {
  if (millis() - lastTouchPoll < TOUCH_INTERVAL) return;
  lastTouchPoll = millis();
  if (screenState == SCR_BOOT1 || screenState == SCR_BOOT2) return;
  uint16_t x = 0, y = 0;
  bool pressed = tft.getTouch(&x, &y);
  if (pressed && !touchDown) { touchDown = true; touchStartX = x; touchStartY = y; touchStartMs = millis(); return; }
  if (!pressed && touchDown) {
    uint32_t dt = millis() - touchStartMs;
    touchDown = false;
    if (dt < 500) handleTap(touchStartX, touchStartY);
  }
}

// =====================================================
// PERIODIC TASKS
// =====================================================
void taskRTC() {
  if (millis() - lastRtcRead < RTC_INTERVAL) return;
  lastRtcRead = millis();
  if (!rtcOK) { snprintf(dateBuf, sizeof(dateBuf), "-"); snprintf(timeBuf, sizeof(timeBuf), "--.--"); return; }
  DateTime now = rtc.now();
  snprintf(dateBuf, sizeof(dateBuf), "%02d-%02d-%04d", now.day(), now.month(), now.year());
  snprintf(timeBuf, sizeof(timeBuf), "%02d.%02d", now.hour(), now.minute());
}

void taskWiFiStatus() {
  if (millis() - lastWifiCheck < WIFI_INTERVAL) return;
  lastWifiCheck = millis();
  wl_status_t current = WiFi.status();
  snprintf(wifiBuf, sizeof(wifiBuf), "%s", current == WL_CONNECTED ? "ON" : "OFF");
  if (current == WL_CONNECTED && lastWiFiStatus != WL_CONNECTED) {
    if (!rtcSyncedThisSession) rtcSyncedThisSession = syncRTCFromNTP();
    fetchAppConfig();
  }
  if (current != WL_CONNECTED) {
    rtcSyncedThisSession = false;
    // Auto retry reconnect setiap 10 detik jika belum terkoneksi dan tidak sedang membuka portal web
    static uint32_t lastReconnectTry = 0;
    if (!wifiPortalActive && millis() - lastReconnectTry > 10000) {
      lastReconnectTry = millis();
      String ssid = loadSSID();
      String pass = loadPASS();
      if (ssid.length() > 0) {
        Serial.printf("[WIFI] Mencoba menyambung kembali ke %s...\n", ssid.c_str());
        WiFi.begin(ssid.c_str(), pass.c_str());
      }
    }
  }
  lastWiFiStatus = current;
}

void taskTemp() {
  if (millis() - lastTempRead < TEMP_INTERVAL) return;
  lastTempRead = millis();
  float v = thermocouple.readCelsius();
  if (isnan(v)) return;
  tempC = v;
  lastValidTempMs = millis(); // [BUG FIX] Catat waktu bacaan valid terakhir
  if (isnan(tempFiltered)) tempFiltered = v;
  else tempFiltered = 0.85f * tempFiltered + 0.15f * v;
}

void taskLoadCell() {
  if (!scaleReady) return;
  if (sysState != ST_WEIGHT_INPUT && sysState != ST_WEIGHT_OUTPUT) return;
  if (millis() - lastLoadCellRead < LOADCELL_INTERVAL) return;
  lastLoadCellRead = millis();

  if (scale.is_ready()) {
    float w = scale.get_units(1);
    if (isnan(w)) return;
    if (w < 0) w = 0;
    // [BUG FIX #1] Gunakan alpha lebih besar (0.25) agar filter lebih responsif
    // Kondisi == 0.0f dihapus karena tidak reliable untuk float (precision issue)
    // Gunakan threshold kecil sebagai pengganti "belum diinisialisasi"
    if (lastShownWeight == -9999.0f || weightFilteredGrams == 0.0f) {
      weightFilteredGrams = w; // seed pertama kali langsung pakai nilai raw
    } else {
      weightFilteredGrams = (0.75f * weightFilteredGrams) + (0.25f * w);
    }
    Serial.printf("[SCALE] raw=%.1f filtered=%.1f g\n", w, weightFilteredGrams);
  } else {
    Serial.println("[SCALE] HX711 not ready");
  }
}

void taskHeaterControl() {
  if (sysState != ST_PROCESS || isnan(tempFiltered) || isPaused) {
    digitalWrite(SSR_HEATER, SSR_OFF);
    return;
  }

  // [BUG FIX SAFETY] Jika sensor suhu tidak kirim data valid > 10 detik, matikan heater
  // Mencegah heater terus menyala ketika sensor terputus permanen
  const uint32_t TEMP_SENSOR_TIMEOUT_MS = 10000;
  if (lastValidTempMs > 0 && millis() - lastValidTempMs > TEMP_SENSOR_TIMEOUT_MS) {
    digitalWrite(SSR_HEATER, SSR_OFF);
    Serial.println("[SAFETY] Sensor suhu timeout! Heater dimatikan paksa.");
    return;
  }

  if (countdownRemainSec <= (countdownTotalSec / 3)) {
    digitalWrite(SSR_HEATER, SSR_OFF);
    heaterInCooldown = false; // Reset state
    return; // Stop fungsi di sini, sisa kode di bawah tidak akan dieksekusi
  }
  // ============================================
  uint32_t now = millis();
  if (tempFiltered > HEATER_TRIP_TEMP_C && !heaterInCooldown) {
    heaterInCooldown = true;
    heaterCooldownStart = now;
    digitalWrite(SSR_HEATER, SSR_OFF);
    return;
  }
  if (heaterInCooldown) {
    digitalWrite(SSR_HEATER, SSR_OFF);
    if (now - heaterCooldownStart < HEATER_COOLDOWN_MS) return;
    heaterInCooldown = false;
    if (tempFiltered > HEATER_TRIP_TEMP_C) {
      heaterInCooldown = true;
      heaterCooldownStart = now;
      digitalWrite(SSR_HEATER, SSR_OFF);
      return;
    }
  }
  digitalWrite(SSR_HEATER, SSR_ON);
}

void taskCountdown() {
  if (sysState != ST_PROCESS || isPaused) return;
  uint32_t nowMs = millis();
  bool ticked = false;
  while (nowMs - countdownLastTick >= 1000) {
    countdownLastTick += 1000;
    if (countdownRemainSec > 0) {
      countdownRemainSec--;
      ticked = true;
    } else break;
  }

  // Simpan state ke NVS setiap 60 detik
  if (ticked && countdownRemainSec > 0 && countdownRemainSec % 60 == 0) {
    saveProcessState();
  }

  if (countdownRemainSec == 0) {
    stopProcessTimerAndRelay();
    sysState = ST_WEIGHT_OUTPUT;
    // [BUG FIX #3] Reset filter timbangan agar sesi berat akhir mulai dari bersih
    weightFilteredGrams = 0.0f;
    lastShownWeight = -9999.0f;
    saveProcessState();
    sendImmediateIoTUpdate("Menunggu Timbang Hasil");
    renderCurrentScreen(true);
  }
}

void taskFinishedReset() {
  if (sysState != ST_FINISHED) return;
  if (millis() - finishedAtMs >= 3000) {
    sysState = ST_IDLE;
    beratAwal = 0.0f;
    beratAkhir = 0.0f;
    clearProcessState();
    renderCurrentScreen(true);
    Serial.println("[STATE] Auto-reset dari FINISHED ke IDLE");
  }
}

void taskUi() {
  if (millis() - lastUiRefresh < UI_INTERVAL) return;
  lastUiRefresh = millis();

  if (isPaused) {
    static uint32_t lastBlink = 0;
    if (millis() - lastBlink > 500) {
      pauseBlinkOn = !pauseBlinkOn;
      lastBlink = millis();
      if (screenState == SCR_DASH1) drawCountdownCard(true);
    }
  } else {
    pauseBlinkOn = false;
  }

  if (screenState == SCR_DASH1) {
    if (strcmp(dateBuf, lastDateDrawn) != 0) { drawDateOnly(); strncpy(lastDateDrawn, dateBuf, sizeof(lastDateDrawn)); }
    if (strcmp(timeBuf, lastTimeDrawn) != 0) { drawTimeOnly(); strncpy(lastTimeDrawn, timeBuf, sizeof(lastTimeDrawn)); }
    if (strcmp(wifiBuf, lastWifiDrawn) != 0) { drawWifiIconOnly(WiFi.status() == WL_CONNECTED); strncpy(lastWifiDrawn, wifiBuf, sizeof(lastWifiDrawn)); }

    if (sysState != ST_PROCESS) {
      if (lastShownTemp != -9999.0f) { drawTempCard(true); lastShownTemp = -9999.0f; }
    } else if (!isnan(tempC) && fabs(tempC - lastShownTemp) >= 0.1f) {
      drawTempCard(true); lastShownTemp = tempC; drawStartButton(); 
    }

    float currentDisplayWeight = (sysState == ST_PROCESS || sysState == ST_READY_TO_START) ? beratAwal : ((sysState == ST_IDLE) ? 0.0f : weightFilteredGrams);
    // [BUG FIX #2] Turunkan threshold dari 2.0g ke 0.5g agar perubahan kecil tetap ter-update di layar
    if (fabs(currentDisplayWeight - lastShownWeight) >= 0.5f || (sysState == ST_IDLE && lastShownWeight != 0.0f)) {
      drawWeightCard();
    }
    drawCountdownCard(false);
  }
  else if (screenState == SCR_DASH2 || screenState == SCR_WIFI_QR) {
    if (strcmp(dateBuf, lastDateDrawn) != 0) { drawDateOnly(); strncpy(lastDateDrawn, dateBuf, sizeof(lastDateDrawn)); }
    if (strcmp(timeBuf, lastTimeDrawn) != 0) { drawTimeOnly(); strncpy(lastTimeDrawn, timeBuf, sizeof(lastTimeDrawn)); }
    if (strcmp(wifiBuf, lastWifiDrawn) != 0) { drawWifiIconOnly(WiFi.status() == WL_CONNECTED); strncpy(lastWifiDrawn, wifiBuf, sizeof(lastWifiDrawn)); }
  }
}

// =====================================================
// INIT
// =====================================================
void initHardware() {
  pinMode(TFT_BL, OUTPUT); digitalWrite(TFT_BL, HIGH);
  pinMode(TC_CS, OUTPUT); pinMode(TC_SCK, OUTPUT); pinMode(TC_SO, INPUT);
  digitalWrite(TC_CS, HIGH); digitalWrite(TC_SCK, HIGH);
  pinMode(RELAY_CH1, OUTPUT); digitalWrite(RELAY_CH1, RELAY_OFF);
  pinMode(RELAY_CH2, OUTPUT); digitalWrite(RELAY_CH2, RELAY_OFF);
  pinMode(SSR_HEATER, OUTPUT); digitalWrite(SSR_HEATER, SSR_OFF);

  Wire.begin(I2C_SDA, I2C_SCL);
  rtcOK = rtc.begin();
  netClient.setInsecure(); // Set insecure sekali saja saat booting
  applyTheme();
  tft.init(); tft.setRotation(1); tft.setTouch(calData); tft.fillScreen(TFT_WHITE);
  qrcode.init();

  scale.begin(HX711_DT, HX711_SCK);
  if (scale.is_ready()) {
    delay(300); scale.set_scale(scaleCalibrationFactor);
    if (loadScaleOffset()) scale.set_offset(scaleOffset);
    else { scale.tare(20); delay(300); saveScaleOffset(scale.get_offset()); }
    scaleReady = true;
  } else scaleReady = false;
}

void setup() {
  Serial.begin(115200);
  delay(200);
  loadAppConfig();
  loadProcessState();
  initHardware();
  connectSavedWiFi();
  screenState = SCR_BOOT1;
  screenStartMs = millis();
}

void loop() {
  if (screenState == SCR_BOOT1 || screenState == SCR_BOOT2) { runBootSequence(); return; }

  servicePortal();
  renderCurrentScreen();

  taskRTC();
  taskWiFiStatus();
  taskTemp();
  taskLoadCell();
  taskHeaterControl();
  taskRelaySequence();
  taskCountdown();
  taskFinishedReset();
  taskUi();
  taskTouch();
  taskIoTSync();
}