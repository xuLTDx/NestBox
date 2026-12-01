// Records to FleetNest - NestBox_v2O step 2a (WiFi). The path of NestBox_v1F:
// every record goes to the SD file /DATA/<n>.CSV (SD writer, confirmed) and
// into the delivery queue (txqueue.cpp, copied); the net task sends the queue
// in packets and drops a record only after the server's ACK (stored).
// Identity of a record = (boot, PID 0 = ms since boot), as v1F.
//
// Step 2b: the SIM7600 modem (cellmodem.cpp) as the fallback link and its
// GNSS in every record - OFF until CELL=1 (/api/control), not tested yet.
// Step B: engine START/STOP from the car's rpm (K0 0x208) as v1F, a record
// every second while the engine runs.
// Not yet (later steps):
// and standby (step 3), car values (step 4). Until then a record every
// REC_S seconds (default 60, /api/control REC_S=) carries the clock time
// (system clock from NTP / the server's login reply, as v1F does for engine
// event records - addTimeOf), the 12 V level, the chip temperature, the WiFi
// signal, and the SD fingerprint (PID 0x398) every 10 min.
#include "dbglog.h"                  // CD7: detail lines only with DEBUG=1
#include "crashloop.h"
#include "wdt.h"
#include "errreport.h"
#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <nvs.h>
#include "store.h"
#include "netlog.h"                  // PG101: nbout = Serial + /api/serial
#include "txqueue.h"
#include "sddigest.h"
#include "sdwriter.h"
#include "teleclient.h"
#include "sniff.h"
#include "cellmodem.h"
#include "cardecode.h"
#include "canbus1.h"
#include "ota.h"
#include "otaverify.h"
#include "standby.h"
#include "profile.h"                      // PG283: car profile from the server
#include "laststep.h"
#include "clocktrust.h"                // PG259

const char* bootResetInfo(char* buf, int cap);   // main.cpp
#include "nbread.h"
#include "nbapn.h"

#define PID_SD_DIGEST  0x398
#define SD_DIGEST_MS   600000UL
#define PID_SNIFF_LEFT 0x393     // sniff minutes left (v1F: the server sees the sniff state)
// car values (cardecode.cpp); PID numbers as v1F / FleetNest apps/telemetry/pids.py where they exist
#define PID_ODOMETER   0x1A6     // km (v1F: OBD 0xA6 | 0x100)
#define PID_FUEL_CAND  0x391     // fuel candidate, 0.1 L (v1F)
#define PID_FUEL_RAW   0x392     // fuel, raw byte (v1F)
#define PID_CAN_FRAMES 0x389     // CAN frames received (v1F: CAN - prijate ramce) - here: CAN1 since the last record
#define PID_UREA_KM    0x39A     // NEW: AdBlue range before start inhibit, km (candidate)
#define PID_UREA_RAW   0x39B     // NEW: 0x5A8 raw, 8 bytes
#define PID_RPM        0x10C     // rpm (v1F: OBD 0x0C | 0x100)
#define PID_AUTO_READ  0x39F     // NEW: automatic diagnostic read (K0), "<item>;<bus>;<result>;<nrc>;<response bytes>"
#define PID_ENG_STATE  0x39C     // NEW: K0 0x348 engine running state (1 off, 3 running, 4 stop-start ...)
#define PID_COOLANT    0x105     // p81: K0 0x488 coolant C (v1F: OBD 0x05 | 0x100)
#define PID_SPEED_CAN  0x10D     // p81: K0 0x38D speed km/h x 100 (v1F: OBD 0x0D | 0x100 - here x 100)
#define PID_DOORS      0x3A0     // p81: K0 0x412 open doors bits: 1 driver 2 passenger 4 RL 8 RR 16 boot
#define PID_FUEL_BSI   0x3A1     // p81: READ BSI D8C3 fuel, 0.01 L
#define PID_UREA_MEAS  0x3A2     // p81: READ CMM D558 urea measured, raw byte (scale from a refill)
// 0x3A3 (p81 D517 "ml") no longer sent - PG-p10: the 1-byte x 62.5 decoding was wrong, see 0x3A6
#define PID_UREA_D517  0x3A6     // PG-p10: READ CMM D517 2 bytes raw (AdBlue remaining candidate)
#define PID_FUEL_CALC  0x3A7     // PG-p10: READ BSI D8C4 fuel calculated, 0.01 L
#define PID_FUEL_PCT   0x3A8     // PG-p10: READ BSI D8C5 fuel displayed, %
#define PID_REFUEL_VOL 0x3A9     // PG-p12: K0 0x432 byte 4 added fuel volume, raw
#define PID_REFUEL_CNT 0x3AA     // PG-p12: K0 0x432 byte 6 bits 2-0 refuel counter
#define PID_CREW       0x3A4     // p83: bit0 driver belt, bit1 passenger belt, bit2 passenger seated
#define PID_SPEED_DISP 0x3A5     // p83: speed as on the cluster (BSI D8F9), km/h
#define PID_LOCK_CAN   0x3AC     // PG280: K0 0x512 byte 1 raw (lock candidate bit 4), in the record after each change
#define PID_CREW_CAN   0x3AB     // PG55/PG57: K0 0x572 byte 0, byte 4, 0x4F2 byte 3 raw (belt / seat candidates), in the record after each change
#define PID_ENGINE_EVENT      0x380   // v1F: 1 = START, 2 = STOP
#define PID_ENGINE_EVENT_TIME 0x381   // v1F: unix time of the event
#define CAR_FRESH_MS   5000
// engine (v1F engineTick rules): START = rpm > 0 within 3 s; STOP = the engine ECU silent
// (no 0x208 for ENGINE_SILENT_MS = ignition off), timed at the last rpm > 0; rpm 0 with the
// ECU on the bus (stop-start at a light) is NOT a stop
#define ENGINE_SILENT_MS 10000
#define DRIVE_REC_MS     1000     // a record every second while the engine runs (v1F)
#define ADC_12V_PIN    36        // ADC1 channel 0 (OVMS esp32adc)
#define ADC_12V_FACTOR 195.7f    // raw / factor = volts (OVMS default system.adc factor12v; this unit NOT calibrated)

extern "C" uint8_t temprature_sens_read();
extern const char FW_BUILD_STR[];

nvs_handle_t nvs;                // txqueue.cpp uses it (v1F: the same "storage" namespace)
static DataLog s_log;
static TeleClientUDP s_client;
static WifiLink s_wifi;
static CellLink s_cell;
static volatile bool s_cellOn;               // NVS CELL (default 0 until tested on 12 V)
static volatile bool s_cellUp;
static GnssFix s_fix;                        // last valid reading - read and written only through fixGet / fixSet
// PG-p19 (3.11.2026): the record task never waits for the modem. why: makeRecord() asked the modem itself
// (AT+CSQ every record, the AT GNSS query when no NMEA) and waited for its lock without a limit; a pull-OTA
// over the modem held that lock up to 5 s per read (the AT+CCH read, gone since NAVRH 9) - Peugeot 3.11 boot 149/151/152:
// 4-5 s without records exactly during OTA-PULL (not on SD either). As v1F (telelogger.ino 3413: the RSSI
// read in the network task, 2548: the record only takes the variable). The record now takes the NMEA fix
// (memory, CellLink::gnssPushed) or the last values cellTask read from the modem (s_fix, s_csq).
static portMUX_TYPE s_fixMux = portMUX_INITIALIZER_UNLOCKED;   // s_fix is written by the record, cell and loop tasks
static GnssFix fixGet() { portENTER_CRITICAL(&s_fixMux); GnssFix f = s_fix; portEXIT_CRITICAL(&s_fixMux); return f; }
static void fixSet(const GnssFix& f) { portENTER_CRITICAL(&s_fixMux); s_fix = f; portEXIT_CRITICAL(&s_fixMux); }
static volatile int s_csq;                   // dBm from cellTask (0 = unknown)
static volatile uint32_t s_csqAt;            // millis() of that reading
static char s_vin[18];                        // PG233: the car's VIN (vinTick), "" = not read yet
#define CSQ_EVERY_MS 10000UL                 // cellTask reads it this often
#define CSQ_FRESH_MS 30000UL                 // older = not put into the record
// p66: GNSS start mode for the boot after a GPS_TEST sleep (one-shot), time to the first fix reported once
RTC_DATA_ATTR static char s_gpsNext;
static bool s_ttffSent;
void telemetryGpsStartNext(char mode) { s_gpsNext = mode; }
static void ttffCheck()
{
  GnssFix fx = fixGet();
  if (s_ttffSent || !fx.valid || !s_cell.gpsStartedAt()) return;
  s_ttffSent = true;
  char m[57];
  // PG150: a fix older than the GNSS start = ttff 0 + "pre". Why: Peugeot 27.10. boot 82 sent "GPS ttff=4294967s
  // boot=4s" - fx.at was before gpsStartedAt() and the unsigned difference wrapped. startGnss() sets the start time
  // only after up to 2 s + 2 s of commands; a GNSS still running from before (OVMS simcom_7600.cpp: it may) sends
  // NMEA with a fix meanwhile (NEOVERENE that this was the case in boot 82, the numbers fit).
  bool pre = (int32_t)(fx.at - s_cell.gpsStartedAt()) < 0;
  snprintf(m, sizeof(m), "GPS ttff=%lus%s boot=%lus mode=%c ok=%d sats=%u",
           pre ? 0UL : (unsigned long)((fx.at - s_cell.gpsStartedAt()) / 1000), pre ? " pre" : "",
           (unsigned long)(fx.at / 1000), s_cell.gpsMode(), s_cell.gpsStartOk() ? 1 : 0, (unsigned)fx.sats);
  statusLine(m);
}
static char s_apn[40] = "internet";          // the CELL_APN in force (NVS), home operator 4ka
static volatile uint32_t s_recS = 60;
static volatile bool s_otaReq;

void logNetEvent(const char* text) { s_log.logEvent(text); }
bool telemetryWifiForData();                 // PG164, below netTask

// PG149: the modem start result as ERR/OK (errreport.h). The "CELL <status> mux=..." line above says the same in its
// own words, but FleetNest e-mails the Admin only on a line starting "ERR CELL noanswer" (handoff 11.11.2026).
static void cellStartErr(bool up, const char* st)
{
  static const struct { const char* status; const char* what; } k[] = {
    {"no answer", "noanswer"}, {"CMUX failed", "cmux"}, {"SIM not ready", "sim"}, {"not registered", "notreg"},
    {"PPP failed", "ppp"}};
  for (auto& e : k) {
    if (up) errOk("CELL", e.what);
    else if (!strncmp(st, e.status, strlen(e.status))) errReport("CELL", e.what, strncmp(st, "PPP", 3) ? nullptr : st + 11);
  }
  if (s_cell.gpsStartedAt()) {               // the GNSS start command was sent (after CMUX)
    if (s_cell.gpsStartOk()) errOk("GNSS", "start");
    else errReport("GNSS", "start");
  }
}

// PG151: GNSS errors (agreed 11.11.2026, Vojtech + FleetNest handoff).
// - "ERR GNSS nonmea": the modem runs, no NMEA on port 1 for 10 s (gnssPushed() = -1) -> "OK GNSS nmea".
// - "ERR GNSS nofix <min>min drives=<n>": 2 drives in a row without a single fix, each >= GNSS_NOFIX_MOVE_MS moving by
//   the CAN speed -> "OK GNSS fix" at the next fix. Why not "no fix for N min": an underground garage, a parking house
//   or a tunnel is no fault (Vojtech 11.11.); two whole drives without a fix are - antenna / module. Without a CAN
//   speed (no car profile) nothing counts: the CAN speed is a required value for every car (notes PROJEKT_STAV 7).
//   FleetNest ttff 1.-11.11.: Peugeot max 96 s, U9K4M3G6 max 201 s - far under 10 min.
#define GNSS_NOFIX_MOVE_MS (10UL * 60UL * 1000UL)
#define GNSS_NOFIX_DRIVES  2
RTC_DATA_ATTR static uint8_t s_noFixDrives;   // drives in a row without a fix - kept over the deep sleep between them
RTC_DATA_ATTR static uint32_t s_noFixMin;     // their moving minutes
static uint32_t s_driveMoveMs, s_driveTickAt;
static bool s_driveFix;

static void gnssErrTick(const CarValues& cv, bool engineOn, bool started, bool stopped)
{
  uint32_t ms = millis();
  GnssFix fx = fixGet();
  bool fix = fx.valid && ms - fx.at < 5000;
  if (fix) errOk("GNSS", "nofix", "fix");
  if (started) { s_driveMoveMs = 0; s_driveFix = false; s_driveTickAt = ms; }
  if (engineOn) {
    if (fix) s_driveFix = true;
    bool moving = cv.speedAt && ms - cv.speedAt < 3000 && cv.speedKmh >= 3.0f;
    if (moving && s_driveTickAt) s_driveMoveMs += ms - s_driveTickAt;
    s_driveTickAt = ms;
  }
  if (stopped && s_driveMoveMs >= GNSS_NOFIX_MOVE_MS) {   // a shorter drive changes nothing
    if (s_driveFix) { s_noFixDrives = 0; s_noFixMin = 0; }
    else {
      if (s_noFixDrives < 255) s_noFixDrives++;
      s_noFixMin += s_driveMoveMs / 60000;
      if (s_noFixDrives >= GNSS_NOFIX_DRIVES) {
        char d[32];
        snprintf(d, sizeof(d), "%lumin drives=%u", (unsigned long)s_noFixMin, (unsigned)s_noFixDrives);
        errReport("GNSS", "nofix", d);
      }
    }
  }
  static uint32_t lastNmea;
  if (s_cellUp && ms - lastNmea >= 10000) {
    lastNmea = ms;
    GnssFix g;
    int r = s_cell.gnssPushed(&g);
    if (r < 0) errReport("GNSS", "nonmea");
    else if (r == 1 || s_cell.nmeaSeen()) errOk("GNSS", "nonmea", "nmea");
  }
}
static void loadApn()
{
  char a[40] = "";
  size_t l = sizeof(a);
  if (nvs_get_str(nvs, "CELL_APN", a, &l) == ESP_OK && a[0]) snprintf(s_apn, sizeof(s_apn), "%s", a);
  else snprintf(s_apn, sizeof(s_apn), "internet");
}
void telemetryApnCommand(const char* arg) { nbApnCommand(nvs, arg, "internet"); }
// NAVRH 9: CMUX always (PPP needs it) - CELL_MUX=0 is not possible any more, the stored value is ignored
bool telemetryMuxOn() { return s_cell.muxOn(); }
void telemetrySetCell(bool on) { s_cellOn = on; nvs_set_u8(nvs, "CELL", on ? 1 : 0); nvs_commit(nvs); }
bool wifiRequest(bool on);                    // main.cpp (PG65, PG205)
bool telemetryCell() { return s_cellOn; }
void telemetryKeepPosition(float lat, float lng);
// PG205 (main.cpp wifiSearchNets): the position if known. 60 s, not the record's 5 s: a short loss of the fix must
// not switch the WiFi search on and off.
bool telemetryPosition(float* lat, float* lng)
{
  GnssFix fx = fixGet();
  if (!fx.valid || millis() - fx.at > 60000UL || (!fx.lat && !fx.lng)) return false;
  *lat = fx.lat; *lng = fx.lng;
  telemetryKeepPosition(*lat, *lng);
  return true;
}

// 28.11.2026 (Vojtech "sprav to takto"): the car is driving = speed > DRIVE_KMH - from CAN (cluster speed, fresh
// CAR_FRESH_MS) first, else from a GPS fix of the last 10 s. Not "engine running": at the depot with the engine on the
// car stands, the WiFi is strong. Used by the sniff upload (ota.cpp sniffUpTick).
#define DRIVE_KMH 5.0f
bool telemetryDriving()
{
  uint32_t ms = millis();
  CarValues cv = carValues();
  if (cv.speedAt && ms - cv.speedAt < CAR_FRESH_MS) return cv.speedKmh > DRIVE_KMH;
  GnssFix fx = fixGet();
  return fx.valid && ms - fx.at < 10000UL && fx.kph > DRIVE_KMH;
}

// PG232 (14.11.2026, Vojtech "PG232 ano"): the last position the box had, also over deep sleep (RTC) and a power
// loss (NVS "LASTPOS", written when it moved > 50 m and before every restart / sleep). Why: without a fix the WiFi
// search tried every network of the list (PG205 "nofix") - a car abroad in a garage or just woken tried the
// depot's networks for nothing. Now the last position decides; "all networks" only for a box that never had one.
RTC_DATA_ATTR static float s_lpLat, s_lpLng;
RTC_DATA_ATTR static bool s_lpHave;
static float s_lpSavedLat, s_lpSavedLng;
static bool s_lpLoaded;
static void lpLoad()
{
  if (s_lpLoaded) return;
  s_lpLoaded = true;
  float v[2];
  size_t l = sizeof(v);
  if (nvs_get_blob(nvs, "LASTPOS", v, &l) == ESP_OK && l == sizeof(v)) {
    s_lpSavedLat = v[0]; s_lpSavedLng = v[1];
    if (!s_lpHave) { s_lpLat = v[0]; s_lpLng = v[1]; s_lpHave = true; }
  }
}
static uint32_t s_lpSavedAt;
static void lpSave()
{
  if (!s_lpHave || (s_lpLat == s_lpSavedLat && s_lpLng == s_lpSavedLng)) return;
  float v[2] = {s_lpLat, s_lpLng};
  if (nvs_set_blob(nvs, "LASTPOS", v, sizeof(v)) == ESP_OK && nvs_commit(nvs) == ESP_OK) { s_lpSavedLat = v[0]; s_lpSavedLng = v[1]; }
  s_lpSavedAt = millis() | 1;
}
// PG308 (23.11.2026, Vojtech "308 ano"): while the engine runs at most one LASTPOS write per LP_DRIVE_MS; with the
// engine off at once (> 50 m moved), and always before a restart / sleep (telemetryBeforeRestart).
// Why: every NVS commit is a flash write; the CAN1 receive interrupt is not in IRAM (Arduino libs sdkconfig
// CONFIG_TWAI_ISR_IN_IRAM not set) and cannot run while the flash cache is off -> the 64-byte TWAI RX FIFO overflows.
// J0 19.-23.11.: "ERR CAN1 overrun +15..+32" in every drive 3-8 min after the start and again every 10 min, +211 / +187
// while the OTA image was written to flash (23.11. 13:09 / 13:12). The 50 m rule wrote LASTPOS every ~3.6 s at 50 km/h.
// Lost by this: at most 5 min of position after a power loss while driving (the WiFi choice after it, PG232).
#define LP_DRIVE_MS (5UL * 60UL * 1000UL)
bool telemetryEngineOn();
void telemetryKeepPosition(float lat, float lng)
{
  lpLoad();
  s_lpLat = lat; s_lpLng = lng; s_lpHave = true;
  float dy = (lat - s_lpSavedLat) * 111320.0f, dx = (lng - s_lpSavedLng) * 111320.0f * cosf(lat * 0.0174533f);
  if (dx * dx + dy * dy <= 50.0f * 50.0f) return;
  if (telemetryEngineOn() && s_lpSavedAt && millis() - s_lpSavedAt < LP_DRIVE_MS) return;
  lpSave();
}
bool telemetryLastPosition(float* lat, float* lng)
{
  lpLoad();
  if (!s_lpHave) return false;
  *lat = s_lpLat; *lng = s_lpLng;
  return true;
}
void telemetrySetVehicle(const char* p) { carSetProfile(p); nvs_set_str(nvs, "VEH", carProfile()); nvs_commit(nvs); }
void telemetrySetApn(const char* apn) { nvs_set_str(nvs, "CELL_APN", apn); nvs_commit(nvs); loadApn(); s_cell.setApn(s_apn); }
void otaReadyRequested() { s_otaReq = true; otaRequest(); }   // server OTA_READY -> pull-OTA (ota.cpp)
bool telemetryLogin() { return s_client.login; }
uint32_t telemetryRecS() { return s_recS; }
void telemetrySetRecS(uint32_t s) { s_recS = s < 10 ? 10 : s; nvs_set_u32(nvs, "REC_S", s_recS); nvs_commit(nvs); }
uint32_t telemetryFileId() { return s_log.id(); }
int telemetryStatus(char* buf, int size)
{
  int n = snprintf(buf, size, "devid=%s login=%d link=%s cell=%d/%s mux=%d/%lu/%lu fix=%d sats=%u tx=%lu txB=%lu rxB=%lu file=%lu rec_s=%lu ota_req=%d ",
                   devid, s_client.login ? 1 : 0, s_client.link ? s_client.link->name() : "-", s_cellOn ? 1 : 0,
                   s_cell.status(), s_cell.muxOn() ? 1 : 0, (unsigned long)s_cell.muxFrames(),
                   (unsigned long)s_cell.muxErrors(), fixGet().valid ? 1 : 0, (unsigned)fixGet().sats, (unsigned long)s_client.txCount,
                   (unsigned long)s_client.txBytes, (unsigned long)s_client.rxBytes, (unsigned long)s_log.id(),
                   (unsigned long)s_recS, s_otaReq ? 1 : 0);
  txqStatus(buf + n, size - n);
  return strlen(buf);
}

// PG285 (22.11.2026, Vojtech "285 kalibráciu môžeš robiť"): the 12 V factor per box, stored in NVS "ADC_F".
// Why: 2Z on the lab supply 19.11. showed 13.31 V at 13.49 V on the supply (-0.18 V); the divider + ADC differ per
// unit and OVMS3 calibrates every box the same way (system.adc factor12v, web "12V calibration" slider,
// web_cfg_vehicle.cpp:287). CAL12V=<real volts> computes it from the reading now; CAL12V=0 = back to 195.7.
// The standby thresholds (standby.cpp rawX4, ULP) use the same factor, so wake / sleep levels stay right.
#define ADC_F_MIN 150.0f                     // outside = a wrong entry (e.g. volts typed as mV), refused
#define ADC_F_MAX 250.0f
static float s_adcF = ADC_12V_FACTOR;
float adc12vFactor() { return s_adcF; }
float read12V()
{
  uint32_t raw = 0;
  for (int i = 0; i < 5; i++) raw += analogRead(ADC_12V_PIN);
  return raw / 5.0f / s_adcF;
}
static void adcFactorLoad()
{
  uint32_t bits = 0;
  float f;
  if (nvs_get_u32(nvs, "ADC_F", &bits) != ESP_OK) return;
  memcpy(&f, &bits, 4);
  if (f >= ADC_F_MIN && f <= ADC_F_MAX) s_adcF = f;
}
// "CAL12V=<volts>" -> out = the answer line; true = stored
bool telemetryCal12V(const char* arg, char* out, int cap)
{
  float volts = atof(arg);
  if (volts == 0) {
    nvs_erase_key(nvs, "ADC_F");
    nvs_commit(nvs);
    s_adcF = ADC_12V_FACTOR;
    snprintf(out, cap, "CAL12V OK reset f=%.2f %.2fV", s_adcF, read12V());
    return true;
  }
  if (volts < 9 || volts > 16) { snprintf(out, cap, "CAL12V ERR volts 9-16 (or 0 = reset)"); return false; }
  uint32_t raw = 0;
  for (int i = 0; i < 40; i++) { raw += analogRead(ADC_12V_PIN); delay(2); }
  float f = raw / 40.0f / volts;
  if (f < ADC_F_MIN || f > ADC_F_MAX) { snprintf(out, cap, "CAL12V ERR factor %.1f out of %d-%d", f, (int)ADC_F_MIN, (int)ADC_F_MAX); return false; }
  float was = s_adcF;
  uint32_t bits;
  memcpy(&bits, &f, 4);
  bool ok = nvs_set_u32(nvs, "ADC_F", bits) == ESP_OK && nvs_commit(nvs) == ESP_OK;
  if (ok) s_adcF = f;
  snprintf(out, cap, ok ? "CAL12V OK f=%.2f was %.2f" : "CAL12V ERR nvs f=%.2f was %.2f", f, was);
  return ok;
}

// one value into both the SD file ("<pid>,<v>") and the wire record ("<pid>:<v>")
struct Rec {
  CStorageRAM wire;
  char buf[512];
  void begin(uint32_t ts) { wire.init(buf, sizeof(buf)); wire.timestamp(ts); s_log.timestamp(ts); }
  void u32(uint16_t pid, uint32_t v) { wire.log(pid, &v, 1); s_log.log(pid, &v, 1); }
  void i32(uint16_t pid, int32_t v) { wire.log(pid, &v, 1); s_log.log(pid, &v, 1); }
  void u32n(uint16_t pid, uint32_t* v, uint8_t n) { wire.log(pid, v, n); s_log.log(pid, v, n); }
  void f(uint16_t pid, float v, const char* fmt) { wire.log(pid, &v, 1, fmt); s_log.log(pid, &v, 1, fmt); }
  void push(uint32_t ts)
  {
    int len = wire.length();
    if (len && buf[len - 1] == ',') len--;
    if (!txqPush(ts, buf, len)) nbout.println("[TXQ] record not queued");
    sdwDataMark(ts);             // confirmed to the queue once the card has these lines
  }
};

static volatile bool s_engineOn;
bool telemetryEngineOn() { return s_engineOn; }
static volatile bool s_recNow;                // standby.cpp: the parked report's record now
static volatile bool s_standby;               // standby.cpp: going to sleep - the modem stays off
void telemetryRecordNow() { s_recNow = true; }
bool telemetryRecordDone() { return !s_recNow; }
// standby.cpp, parked report: one GNSS reading now (true = a fix)
bool telemetryPollFix()
{
  GnssFix g;
  if (!s_cellOn || !s_cell.gnss(&g)) return false;   // the loop task (standby), not the record task
  fixSet(g);
  ttffCheck();
  return true;
}
// standby.cpp: modem (and its GNSS) off before the deep sleep; the cell task does not start it again
void telemetryCellOff()
{
  s_standby = true;
  if (s_cellOn) { s_cellUp = false; s_cell.powerOff(); logNetEvent("CELL OFF standby"); }
}
CellLink* telemetryCellLink() { return s_cellUp && s_cell.up() ? &s_cell : nullptr; }   // pull-OTA: PPP has an IP

// ---- automatic diagnostic reads (Peugeot K0, agreed 21.10.2026 "k") ------------------------
// At every engine START and then every 10 min while the engine runs, one UDS 22 read after
// another (1 s apart), only reading services (nbread.h). DIDs from PSA-RE (prototux/PSA-RE
// diag/: CMM DCM62 0x6A8->0x688, BSI2010_EV 0x752->0x652). The CMM answered Launch on CAN1
// (OBD 6/14, sniff 21.10.2026); on which bus the BSI answers is not known: CAN2 (OBD 3/8)
// first, then CAN1 - the bus that answered is kept for the boot. Raw response into the next
// record (PID 0x39F) and an SD event line; FleetNest stores it, decoding comes later.
#define AUTO_READ_EVERY_MS 60000UL     // p83: every minute (crew / cluster speed), was 10 min
#define AUTO_READ_GAP_MS   1000UL
struct AutoRead { uint32_t tx, rx; uint8_t did[6]; uint8_t buses[2]; };   // p83: up to 3 DIDs per request
// p81 (28.10.2026): BSI and the CMM (Delphi DCM6.2) both answered on CAN2 = OBD 3/8 (READ 28.10)
static const AutoRead K0_READS[] = {
  {0x752, 0x652, {0xD9, 0x97, 0xD9, 0x98, 0xD9, 0x9F}, {2, 1}},   // p83 BSI: belts driver / passenger, passenger seated
  {0x752, 0x652, {0xD8, 0xF9}, {2, 1}},   // p83 BSI: speed as on the cluster
  {0x752, 0x652, {0xD8, 0xC3}, {2, 1}},   // BSI: fuel measured x 0.01 L (verified 28.10)
  {0x6A8, 0x688, {0xD5, 0x58}, {2, 1}},   // CMM: urea volume measured (raw byte, scale at a refill)
  {0x6A8, 0x688, {0xD5, 0x17}, {2, 1}},   // CMM: urea remaining estimated, 2 bytes raw (PG-p10, unit NEOVERENÉ)
  {0x6A8, 0x688, {0xD5, 0x13}, {2, 1}},   // CMM: km before the urea refill (raw)
  {0x6A8, 0x688, {0xD4, 0x15}, {2, 1}},   // CMM: coolant (raw, the DB's -40 not plausible 28.10)
  {0x752, 0x652, {0xDB, 0xED}, {2, 1}},   // BSI: km to the next service
  {0x752, 0x652, {0xDC, 0x5F}, {2, 1}},   // BSI: months to the next service
  {0x6A8, 0x688, {0xD5, 0x1F}, {2, 1}},   // CMM: engine oil dilution
  {0x6A8, 0x688, {0xD4, 0x29}, {2, 1}},   // CMM: oil pressure
  // CVM camera: speed sign read - PG-p13 (3.11.2026): never answered on either bus (187x no reply), not read
  {0x74A, 0x64A, {0xD4, 0x09}, {0, 0}},
  // PG-p5 (2.11.2026): all fuel / urea candidates of the Diagbox DB, raw only (PID 0x39F + SD), to find
  // the one that follows the gauge and the receipts. Appended: items 0-11 keep their numbers.
  // BSI2010_EV: D8C4 fuel calculated, D8C5 fuel displayed, D8E1 range calculated
  {0x752, 0x652, {0xD8, 0xC4, 0xD8, 0xC5, 0xD8, 0xE1}, {2, 1}},
  // BSI2010_EV: D8C2 gauge sender impedance, D8C7 consumption instant, D8C8 consumption trip 1 average
  {0x752, 0x652, {0xD8, 0xC2, 0xD8, 0xC7, 0xD8, 0xC8}, {2, 1}},
  {0x75F, 0x65F, {0xD7, 0x03}, {2, 1}},   // cluster: fuel gauge needle (D703 changed in the 29.10 scan)
  {0x75F, 0x65F, {0xD7, 0x02}, {2, 1}},   // cluster: D702 (DB: rev counter needle; fell in the 29.10 scan)
  {0x6A8, 0x688, {0xD5, 0x5A}, {2, 1}},   // CMM DCM62: fuel added at the last refill (DB x0.5 L)
  {0x6A8, 0x688, {0xD5, 0x7E}, {2, 1}},   // CMM DCM62: diesel additive (DPF) remaining, ml (DB)
  {0x6A8, 0x688, {0xD5, 0x6A}, {2, 1}},   // CMM DCM62: fuel level minimum (flag)
  {0x6A8, 0x688, {0xD5, 0x68}, {2, 1}},   // CMM DCM62: urea injected, x0.015625 mg/stroke (DB)
  // CMM DCM62: urea tank temperature - PG-p13: always NRC 0x31 (not supported, 134x), not read
  {0x6A8, 0x688, {0xD5, 0x6D}, {0, 0}},
  // PG-p11 (3.11.2026): BSI2010_EV D8C6 fuel flap state (DB: 0 open, 1 closed); read only while the
  // engine runs, so a refuel with the engine off is mostly not seen - kept as raw data only
  {0x752, 0x652, {0xD8, 0xC6}, {2, 1}},
};
#define K0_READS_N (sizeof(K0_READS) / sizeof(K0_READS[0]))
#define AUTO_Q 8
static uint8_t s_autoQ[AUTO_Q][5 + NB_READ_RECORD_MAX];
static int s_autoQLen[AUTO_Q];
static uint8_t s_autoHead, s_autoCount;
static portMUX_TYPE s_autoMux = portMUX_INITIALIZER_UNLOCKED;

static void autoReadPush(uint8_t item, uint8_t bus, int res, uint8_t nrc, const uint8_t* resp, int len)
{
  portENTER_CRITICAL(&s_autoMux);
  uint8_t slot = (s_autoHead + s_autoCount) % AUTO_Q;
  if (s_autoCount == AUTO_Q) s_autoHead = (s_autoHead + 1) % AUTO_Q; else s_autoCount++;
  uint8_t* q = s_autoQ[slot];
  q[0] = item; q[1] = bus; q[2] = (uint8_t)res; q[3] = nrc;
  int n = len < NB_READ_RECORD_MAX ? len : NB_READ_RECORD_MAX;
  if (n > 0) memcpy(q + 4, resp, n);
  s_autoQLen[slot] = 4 + (n > 0 ? n : 0);
  portEXIT_CRITICAL(&s_autoMux);
}

static int autoReadForRecord(uint8_t* out, int cap)
{
  int n = 0;
  portENTER_CRITICAL(&s_autoMux);
  if (s_autoCount) {
    n = s_autoQLen[s_autoHead] < cap ? s_autoQLen[s_autoHead] : cap;
    memcpy(out, s_autoQ[s_autoHead], n);
    s_autoHead = (s_autoHead + 1) % AUTO_Q;
    s_autoCount--;
  }
  portEXIT_CRITICAL(&s_autoMux);
  return n;
}

// PG283: the list of automatic reads = the server profile's UDS items, else the fixed K0_READS (VEH=K0).
// One item: its fixed number (PID 0x39F, FleetNest pids.AUTO_READS), tx / rx, the request, the buses to try.
#define READS_MAX 256                         // item numbers are uint8 (0x39F); FleetNest numbers them across profiles
                                              // (K0 0-21, VW 2K 100-108, FN267 22.11.) - 64 would skip off / bus memory
static int readsCount()
{
  const Profile* pf = profileGet();
  if (pf) return pf->nUds;
  return strcmp(carProfile(), "K0") ? 0 : (int)K0_READS_N;
}
static bool readsItem(int i, NbRead* r, uint8_t* num, uint8_t buses[2])
{
  memset(r, 0, sizeof(*r));
  r->req[0] = 0x22; r->reqLen = 1;
  const Profile* pf = profileGet();
  if (pf) {
    const ProfUds& u = pf->uds[i];
    *num = u.num; buses[0] = u.buses[0]; buses[1] = u.buses[1];
    r->txId = u.tx; r->rxId = u.rx;
    for (int k = 0; k < u.nDid; k++) { r->req[r->reqLen++] = u.did[k] >> 8; r->req[r->reqLen++] = u.did[k] & 0xFF; }
    return true;
  }
  const AutoRead& a = K0_READS[i];
  *num = i; buses[0] = a.buses[0]; buses[1] = a.buses[1];
  r->txId = a.tx; r->rxId = a.rx;
  for (int k = 0; k < 6 && a.did[k]; k += 2) { r->req[r->reqLen++] = a.did[k]; r->req[r->reqLen++] = a.did[k + 1]; }
  return true;
}

// PG283 (Vojtech 18.11. "tak to vyriešte"): an item this car never answers is not asked any more IN THIS CAR.
// Why: one profile serves several cars (K0: Peugeot with the DCM62 engine unit, Toyota) - an item verified on one
// may not exist on the other; asked every minute it only loads the bus (PG-p13: CVM D409 187x no reply).
// Counted: no reply on any bus, or NRC 0x31 (request out of range = not supported). Not counted: NRC 0x22 etc.
// (conditions not correct - e.g. engine off) and a timeout in the middle of an answer. 5 misses over >= 2 engine
// starts -> off in this box, status line "PROFIL <n> off <why>"; asked again after 30 days (valid clock) or when
// the profile version changes. Kept in NVS "PDIS" (version + time per item number) over sleeps and restarts.
struct ReadsOff { char ver[17]; uint32_t at[READS_MAX]; };
static ReadsOff s_off;
static uint8_t s_miss[READS_MAX], s_missStarts[READS_MAX];
static uint16_t s_missStartNo[READS_MAX], s_startNo;
#define READS_RETRY_S (30L * 24L * 3600L)
static void readsOffLoad()
{
  static bool loaded;
  const Profile* pf = profileGet();
  const char* ver = pf ? pf->ver : "K0";
  if (loaded && !strcmp(s_off.ver, ver)) return;
  size_t l = sizeof(s_off);
  if (!loaded && nvs_get_blob(nvs, "PDIS", &s_off, &l) != ESP_OK) memset(&s_off, 0, sizeof(s_off));
  loaded = true;
  if (strcmp(s_off.ver, ver)) {                         // another profile version: every item is asked again
    memset(&s_off, 0, sizeof(s_off));
    snprintf(s_off.ver, sizeof(s_off.ver), "%s", ver);
    nvs_set_blob(nvs, "PDIS", &s_off, sizeof(s_off));
    nvs_commit(nvs);
  }
}
static bool readsIsOff(uint8_t num)
{
  if (!s_off.at[num]) return false;
  time_t now = time(nullptr);
  if (s_off.at[num] > 1 && now > 1735689600 && (uint32_t)now - s_off.at[num] > READS_RETRY_S) {
    s_off.at[num] = 0;                                  // 30 days: try once more
    nvs_set_blob(nvs, "PDIS", &s_off, sizeof(s_off));
    nvs_commit(nvs);
    return false;
  }
  return true;
}
static void readsResult(uint8_t num, int res, uint8_t nrc)
{
  bool miss = res == NBR_NO_REPLY || (res == NBR_NRC && nrc == 0x31);
  if (!miss) { if (res == NBR_OK) { s_miss[num] = 0; s_missStarts[num] = 0; } return; }
  if (s_missStartNo[num] != s_startNo) { s_missStartNo[num] = s_startNo; s_missStarts[num]++; }
  if (++s_miss[num] < 5 || s_missStarts[num] < 2) return;
  time_t now = time(nullptr);
  s_off.at[num] = now > 1735689600 ? (uint32_t)now : 1;   // 1 = no clock: off until the profile changes
  nvs_set_blob(nvs, "PDIS", &s_off, sizeof(s_off));
  nvs_commit(nvs);
  char m[48];
  snprintf(m, sizeof(m), "PROFIL %u off %s", (unsigned)num, res == NBR_NRC ? "NRC 31" : "no reply");
  statusLine(m);
}

// loop() (the bus owner, as readTick): one read per call when due
static void autoReadTick()
{
  static bool wasOn;
  static int next = -1;
  static uint32_t lastRound, lastItem;
  static uint8_t s_autoBusN[READS_MAX];       // the bus that answered, by item number (0 = not known yet)
  int count = readsCount();
  if (!count) return;
  readsOffLoad();
  const Profile* pf = profileGet();
  uint32_t every = pf ? pf->udsEveryS * 1000UL : AUTO_READ_EVERY_MS;
  bool on = s_engineOn;
  if (on && !wasOn) { next = 0; s_startNo++; }                   // START
  wasOn = on;
  if (on && next < 0 && lastRound && millis() - lastRound >= every) next = 0;
  if (next < 0 || millis() - lastItem < AUTO_READ_GAP_MS) return;
  if (next >= count) { next = -1; lastRound = millis(); return; }
  NbRead r;
  uint8_t num, buses[2];
  readsItem(next, &r, &num, buses);
  if (!buses[0] || readsIsOff(num)) {        // PG-p13: no buses = item switched off, its number stays; PG283: off here
    if (++next >= count) { next = -1; lastRound = millis(); }
    return;
  }
  static uint8_t resp[NB_READ_MAX];
  int len = 0, res = NBR_NO_REPLY;
  uint8_t nrc = 0;
  uint8_t known = s_autoBusN[num];
  for (int k = 0; k < 2; k++) {
    uint8_t bus = known ? (k ? 0 : known) : buses[k];
    if (!bus) break;
    r.bus = bus;
    lastStep("auto read %u bus %u", (unsigned)num, bus);
    res = busExchange(&r, resp, sizeof(resp), &len, &nrc);
    if (res == NBR_OK || res == NBR_NRC) { s_autoBusN[num] = bus; break; }
  }
  if (res == NBR_OK) carFromRead(r.txId, resp, len);    // p81: decoded values into the records
  readsResult(num, res, nrc);
  autoReadPush(num, r.bus, res, nrc, resp, len);
  char line[300];
  nbReadLine(line, sizeof(line), 1000 + num, &r, res, nrc, resp, len);
  s_log.logEvent(line);
  lastItem = millis();
  if (++next >= count) { next = -1; lastRound = millis(); }
}

// PG283: the CAN values of a server profile (profile.h) into the record. "h" = every record while fresh
// (CAR_FRESH_MS, as the fixed K0 values), "z" = once after each change. Rules with "field" >= 0 of one pid go
// together as u32n (K0 0x3AB = 0x572 b0, 0x572 b4, 0x4F2 b3), sent when any of them changed / is fresh.
static uint32_t s_obdVal[PROF_OBD_MAX], s_obdAt[PROF_OBD_MAX];   // PG283: profile OBD answers (obdTick)
struct FastVal { uint8_t raw[8], n; uint32_t chg, sent; };          // PG319: profile "F" answers (fastReadTick)
static FastVal s_fast[PROF_FAST_MAX];
static portMUX_TYPE s_fastMux = portMUX_INITIALIZER_UNLOCKED;     // loop() writes, the record task reads
template <class R> static void profileRecord(R& r, uint32_t ms)
{
  const Profile* pf = profileGet();
  if (!pf) return;
  static uint32_t sent[PROF_CAN_MAX];
  for (uint8_t i = 0; i < pf->nCan; i++) {
    const ProfCan& c = pf->can[i];
    if (c.field > 0) continue;                          // sent with its field 0
    ProfVal v;
    bool seen = profileCanValue(i, &v);
    if (c.field == 0) {
      uint32_t vals[8] = {0};
      uint8_t n = 1;
      bool any = false, fresh = false;
      for (uint8_t j = 0; j < pf->nCan; j++) {
        const ProfCan& o = pf->can[j];
        if (o.pid != c.pid || o.field < 0 || o.field >= 8) continue;
        ProfVal w;
        if (!profileCanValue(j, &w)) continue;
        vals[o.field] = w.val;
        if (o.field + 1 > n) n = o.field + 1;
        if (w.chg != sent[j]) any = true;
        if (ms - w.at < CAR_FRESH_MS) fresh = true;
      }
      if (c.change ? !any : !fresh) continue;
      for (uint8_t j = 0; j < pf->nCan; j++) {
        ProfVal w;
        if (pf->can[j].pid == c.pid && pf->can[j].field >= 0 && profileCanValue(j, &w)) sent[j] = w.chg;
      }
      r.u32n(c.pid, vals, n);
      continue;
    }
    if (!seen) continue;
    if (c.change ? v.chg == sent[i] : ms - v.at >= CAR_FRESH_MS) continue;
    sent[i] = v.chg;
    if (c.raw) { r.wire.log(c.pid, v.raw, v.rawN); s_log.log(c.pid, v.raw, v.rawN); }
    else if ((int32_t)v.val < 0) r.i32(c.pid, (int32_t)v.val);
    else r.u32(c.pid, v.val);
  }
  for (uint8_t i = 0; i < pf->nObd; i++)                // OBD answers while fresh (2 periods + 5 s)
    if (s_obdAt[i] && ms - s_obdAt[i] < pf->obd[i].everyS * 2000UL + 5000) r.u32(pf->obd[i].pid, s_obdVal[i]);
  for (uint8_t i = 0; i < pf->nFast; i++) {             // PG319: fast reads once after each change, raw bytes
    FastVal f;
    portENTER_CRITICAL(&s_fastMux);
    f = s_fast[i];
    s_fast[i].sent = s_fast[i].chg;
    portEXIT_CRITICAL(&s_fastMux);
    if (f.chg == f.sent || !f.n) continue;
    r.wire.log(pf->fast[i].pid, f.raw, f.n);
    s_log.log(pf->fast[i].pid, f.raw, f.n);
  }
}

// event: 0 = a regular record, 1 = START, 2 = STOP (timed at `when`, the record's own time)
static void makeRecord(int event = 0, time_t when = 0)
{
  static Rec r;
  static uint32_t lastDigest;
  uint32_t ts = millis();
  r.begin(ts);
  if (event) {
    r.u32(PID_ENGINE_EVENT, event);
    if (clockTrusted() && when > 1735689600) {   // PG259: not with the fast clock after a sleep
      r.u32(PID_ENGINE_EVENT_TIME, (uint32_t)when);
      struct tm u;
      gmtime_r(&when, &u);
      r.u32(0x10, (uint32_t)u.tm_hour * 1000000 + u.tm_min * 10000 + u.tm_sec * 100);
      r.u32(0x11, (uint32_t)u.tm_mday * 10000 + (u.tm_mon + 1) * 100 + (u.tm_year % 100));
    }
  }
  GnssFix g;
  int gp = s_cellOn ? s_cell.gnssPushed(&g) : -1;
  if (gp == 1) { fixSet(g); ttffCheck(); }   // PG-p19: memory only, no AT
  static uint32_t gpsDbgAt;                   // CD7 D: GPS every 10 s with DEBUG=1 (Peugeot 28.11. 4 min without NMEA)
  if (dbglogOn() && millis() - gpsDbgAt >= 10000) {
    gpsDbgAt = millis();
    GnssFix f = fixGet();
    dbgout.printf("[GPS] push=%d nmea=%d fix=%d age=%lus sats=%u hdop=%.1f kph=%.0f\n", gp, s_cell.nmeaSeen() ? 1 : 0,
                  f.valid ? 1 : 0, f.valid ? (unsigned long)((millis() - f.at) / 1000) : 0UL, (unsigned)f.sats, f.hdop, f.kph);
  }
  GnssFix fx = fixGet();         // the NMEA fix above, or the AT reading of cellTask
  bool fresh = fx.valid && millis() - fx.at < 5000;
  // PG258 (15.11.2026, Vojtech "pg258 áno"): one GNSS reading goes into ONE regular record only. Why: J0 15.11.
  // around both OTAs (14:17:21 boot 59, 17:03:05 + 17:03:28 boot 61 UTC) the modem paused NMEA (cause NEOVERENÉ)
  // and 5 records in a row carried the same old fix with its old time (still "fresh" < 5 s) - 5 records with one
  // time and a car "standing" at the last position (tunnel entry, any NMEA gap). Now a reading already used gives a
  // record with the clock's time and no position at once (the same as before after 5 s). Event records only borrow
  // the position (their time is the event's), so they do not use the reading up.
  static uint32_t usedAt;
  if (fresh && !event && fx.at == usedAt) fresh = false;
  if (fresh && !event) usedAt = fx.at;
  if (fresh && event) {          // an event record carries the event's time (above), the position only
    r.f(PID_GPS_LATITUDE, fx.lat, "%f");
    r.f(PID_GPS_LONGITUDE, fx.lng, "%f");
    if (fx.sats) r.u32(PID_GPS_SAT_COUNT, fx.sats);
  } else if (fresh) {                   // as v1F processGPS(): the GNSS time also sets the clock
    struct tm t = {};
    t.tm_mday = fx.date / 10000; t.tm_mon = (fx.date / 100) % 100 - 1; t.tm_year = fx.date % 100 + 100;
    t.tm_hour = fx.time / 1000000; t.tm_min = (fx.time / 10000) % 100; t.tm_sec = (fx.time / 100) % 100;
    time_t gnow = mktime(&t), now0 = time(nullptr);
    (void)now0;
    clockSetFrom(gnow, "gnss");   // PG259: sets when off > 2 s, the clock is trusted from now
    r.u32(0x10, fx.time);
    r.u32(0x11, fx.date);
    r.f(PID_GPS_LATITUDE, fx.lat, "%f");
    r.f(PID_GPS_LONGITUDE, fx.lng, "%f");
    r.f(PID_GPS_ALTITUDE, fx.alt, "%.1f");
    r.f(PID_GPS_SPEED, fx.kph, "%.1f");
    r.u32(PID_GPS_HEADING, fx.heading);
    if (fx.sats) r.u32(PID_GPS_SAT_COUNT, fx.sats);
    if (fx.hdop > 0) r.u32(PID_GPS_HDOP, (uint32_t)(fx.hdop + 0.5f));
  }
  time_t now = time(nullptr);
  if (!fresh && !event && clockTrusted()) {   // no fix: date and time from the clock as v1F addTimeOf() (PG259: trusted)
    struct tm u;
    gmtime_r(&now, &u);
    r.u32(0x10, (uint32_t)u.tm_hour * 1000000 + u.tm_min * 10000 + u.tm_sec * 100);
    r.u32(0x11, (uint32_t)u.tm_mday * 10000 + (u.tm_mon + 1) * 100 + (u.tm_year % 100));
  }
  r.f(PID_BATTERY_VOLTAGE, read12V() * 100, "%.0f");    // v1F: 0.01 V units (FleetNest: /100 V)
  r.i32(PID_DEVICE_TEMP, (int32_t)((temprature_sens_read() - 32) / 1.8f));
  if (telemetryWifiForData()) r.i32(PID_CSQ, WiFi.RSSI());   // PG164: the signal of the link the data uses
  else if (s_cellUp && s_csq && millis() - s_csqAt < CSQ_FRESH_MS) r.i32(PID_CSQ, s_csq);   // PG-p19: cellTask's reading
  bool snDue = sniffStateDue();               // 27.11.2026: answer to every SNIFF command, also "0" (sniff.cpp)
  if (sniffActive() || snDue) r.u32(PID_SNIFF_LEFT, sniffMinutesLeft());
  static uint32_t lastFrames;
  Can1Stats cs = can1Stats();
  r.u32(PID_CAN_FRAMES, cs.frames - lastFrames);
  lastFrames = cs.frames;
  CarValues cv = carValues();
  uint32_t ms = millis();
  if (cv.odoAt && ms - cv.odoAt < CAR_FRESH_MS) r.u32(PID_ODOMETER, cv.odoKm);
  if (cv.rpmAt && ms - cv.rpmAt < CAR_FRESH_MS) r.u32(PID_RPM, (uint32_t)(cv.rpm + 0.5f));
  if (cv.engAt && ms - cv.engAt < CAR_FRESH_MS) r.u32(PID_ENG_STATE, cv.engState);
  if (cv.fuelAt && ms - cv.fuelAt < CAR_FRESH_MS) {
    r.u32(PID_FUEL_CAND, (uint32_t)(cv.fuelL * 10 + 0.5f));
    r.u32(PID_FUEL_RAW, cv.fuelRaw);
  }
  // p81: doors / coolant / speed from CAN1, fuel / urea from the automatic reads (every 10 min: kept 11 min)
  if (cv.doorsAt && ms - cv.doorsAt < CAR_FRESH_MS) r.u32(PID_DOORS, cv.doors);
  if (cv.coolAt && ms - cv.coolAt < CAR_FRESH_MS) r.i32(PID_COOLANT, cv.coolC);
  if (cv.speedAt && ms - cv.speedAt < CAR_FRESH_MS) r.u32(PID_SPEED_CAN, (uint32_t)(cv.speedKmh * 100 + 0.5f));
  if (cv.fuelBsiAt && ms - cv.fuelBsiAt < 660000UL) r.u32(PID_FUEL_BSI, cv.fuelBsiCl);
  if (cv.ureaMeasAt && ms - cv.ureaMeasAt < 660000UL) r.u32(PID_UREA_MEAS, cv.ureaMeasRaw);
  if (cv.ureaEstAt && ms - cv.ureaEstAt < 90000UL) r.u32(PID_UREA_D517, cv.ureaEstRaw);
  if (cv.fuelCalcAt && ms - cv.fuelCalcAt < 90000UL) {
    r.u32(PID_FUEL_CALC, cv.fuelCalcCl);
    r.u32(PID_FUEL_PCT, cv.fuelDispPct);
  }
  if (cv.refuelAt && ms - cv.refuelAt < CAR_FRESH_MS) {
    r.u32(PID_REFUEL_VOL, cv.refuelVol);
    r.u32(PID_REFUEL_CNT, cv.refuelCnt);
  }
  // PG47 (8.11.2026, FleetNest FN62): once per read - before, the value was repeated in every record up to 90 s
  // (boot 177: "99 km/h" on the cluster speed for ~37 s while the car braked from 100 to 49)
  static uint32_t crewSent, dispSent, c572Sent, c512Sent;
  if (cv.c512Chg != c512Sent) { c512Sent = cv.c512Chg; r.u32(PID_LOCK_CAN, cv.c512b1); }   // PG280
  if (cv.crewAt && cv.crewAt != crewSent) { crewSent = cv.crewAt; r.u32(PID_CREW, cv.crew); }
  if (cv.speedDispAt && cv.speedDispAt != dispSent) { dispSent = cv.speedDispAt; r.u32(PID_SPEED_DISP, cv.speedDisp); }
  if (cv.c572Chg != c572Sent) {                  // PG55: each change of the 0x572 belt candidate once
    c572Sent = cv.c572Chg;
    uint32_t v[3] = {cv.c572b0, cv.c572b4, cv.c4f2b3};
    r.u32n(PID_CREW_CAN, v, 3);
  }
  if (cv.ureaAt && ms - cv.ureaAt < CAR_FRESH_MS) {
    r.u32(PID_UREA_KM, cv.ureaKm);
    uint8_t* u = cv.urea;
    r.wire.log(PID_UREA_RAW, u, 8);
    s_log.log(PID_UREA_RAW, u, 8);
  }
  profileRecord(r, ms);                 // PG283: CAN values of a server profile
  uint8_t ar[5 + NB_READ_RECORD_MAX];   // automatic read result (PID 0x39F), one per record
  int arn = autoReadForRecord(ar, sizeof(ar));
  if (arn) { r.wire.log(PID_AUTO_READ, ar, arn); s_log.log(PID_AUTO_READ, ar, arn); }
  uint8_t rd[3 + NB_READ_RECORD_MAX];   // READ result (nbread.h, PID 0x39D)
  int rn = nbReadForRecord(rd, sizeof(rd));
  if (rn) { r.wire.log(PID_READ_RESULT, rd, rn); s_log.log(PID_READ_RESULT, rd, rn); }
  uint8_t ap[64];                  // APN trial outcome (nbapn.h), once
  int an = nbApnTakeStatus(ap, sizeof(ap));
  if (an) { r.wire.log(PID_APN_STATUS, ap, an); s_log.log(PID_APN_STATUS, ap, an); }
  char cl[57];                     // PG259: the clock drift corrected after a sleep, once per wake
  if (clockTakeLine(cl, sizeof(cl))) statusLine(cl);
  uint8_t ota[64];                 // one pending OTA step line per record (v1F PID 0x399)
  int on = otaTakeStatus(ota, sizeof(ota));
  if (on) { r.wire.log(0x399, ota, on); s_log.log(0x399, ota, on); }
  uint32_t v[6];
  if (txqSdDigestClosed(v)) {
    r.u32n(PID_SD_DIGEST, v, 6);
  } else if ((!lastDigest || millis() - lastDigest >= SD_DIGEST_MS) && txqSdDigest(v)) {
    r.u32n(PID_SD_DIGEST, v, 6);
    lastDigest = millis();
  }
  r.push(ts);
}

// PG-p11 + PG-p12 (3.11.2026): the refuel candidates side by side, compared later with the receipts.
// The level at the last engine STOP is kept (0x612 raw, the last BSI D8C3 / D8C4 reads); when the
// 0x432 refuel counter changes: one status line (+ SD) with the counter, 0x432 byte 4 and the levels
// before / now. The first counter seen after boot only arms it (no line). '-' = not known this boot.
// Sensors cap at 70.0 L, a full tank is ~74.6 L (receipts 28.10 / 2.11) - the comparison shows which fits.
static void refuelTick(const CarValues& cv)
{
  static bool wasOn, armed;
  static uint8_t lastCnt;
  static int stop612 = -1, stopC3 = -1, stopC4 = -1;
  if (wasOn && !s_engineOn) {                  // STOP: the level before a refuel
    stop612 = cv.fuelAt ? cv.fuelRaw : -1;
    stopC3 = cv.fuelBsiAt ? cv.fuelBsiCl : -1;
    stopC4 = cv.fuelCalcAt ? cv.fuelCalcCl : -1;
  }
  wasOn = s_engineOn;
  if (!cv.refuelAt) return;
  if (!armed) { armed = true; lastCnt = cv.refuelCnt; return; }
  if (cv.refuelCnt == lastCnt) return;
  char b612[12], bc3[12], bc4[12], n612[12];   // 11 = "-2147483648" + 0 (ESP-IDF -Wformat-truncation, 5.11.2026)
  if (stop612 >= 0) snprintf(b612, sizeof(b612), "%d", stop612); else strcpy(b612, "-");
  if (stopC3 >= 0) snprintf(bc3, sizeof(bc3), "%d", stopC3); else strcpy(bc3, "-");
  if (stopC4 >= 0) snprintf(bc4, sizeof(bc4), "%d", stopC4); else strcpy(bc4, "-");
  if (cv.fuelAt && millis() - cv.fuelAt < CAR_FRESH_MS) snprintf(n612, sizeof(n612), "%u", cv.fuelRaw); else strcpy(n612, "-");
  char m[57];
  snprintf(m, sizeof(m), "REFUEL cnt %u>%u b4 %u 612 %s>%s C3 %s C4 %s",
           lastCnt, cv.refuelCnt, cv.refuelVol, b612, n612, bc3, bc4);
  lastCnt = cv.refuelCnt;
  statusLine(m);
  logNetEvent(m);
}

static void engineTick()
{
  CarValues cv = carValues();
  uint32_t ms = millis();
  time_t now = time(nullptr);
  bool started = false, stopped = false;
  if (!s_engineOn) {
    if (cv.rpmPosAt && ms - cv.rpmPosAt < 3000) {
      s_engineOn = true;
      started = true;
      logNetEvent("ENGINE START");
      makeRecord(1, now);
    }
  } else if (!cv.rpmAt || ms - cv.rpmAt > ENGINE_SILENT_MS) {
    s_engineOn = false;
    stopped = true;
    time_t when = now - (time_t)((ms - cv.rpmPosAt) / 1000);   // the last rpm > 0
    logNetEvent("ENGINE STOP");
    makeRecord(2, when);
  }
  gnssErrTick(cv, s_engineOn, started, stopped);   // PG151
  refuelTick(cv);
}

// p67 (27.10.2026, as v1F telelogger.ino 2874-2882 DATA_INTERVAL_TABLE / STATIONARY_TIME_TABLE):
// moving = the engine runs (K0 rpm, or the 12 V >= ENGINE_OFF_VOLTAGE = charging) or GPS >= 3 km/h;
// a record every 1 s while moving, then 2 s (still 10-60 s), 5 s (60-180 s), REC_S after 180 s
static uint32_t recordEveryMs()
{
  static uint32_t lastMove, lastCheck;
  static bool moving;
  uint32_t ms = millis();
  if (!lastCheck || ms - lastCheck >= 1000) {
    lastCheck = ms;
    GnssFix fx = fixGet();
    bool gpsMove = fx.valid && ms - fx.at < 5000 && fx.kph >= 3.0f;
    moving = s_engineOn || read12V() >= ENGINE_OFF_VOLTAGE || gpsMove;
    if (moving || !lastMove) lastMove = ms;
  }
  uint32_t still = (ms - lastMove) / 1000;
  if (still < 10) return 1000;
  if (still < 60) return 2000;
  if (still < 180) return 5000;
  return s_recS * 1000UL;
}

// PG155 (wdt.h): limits of the own watchdog. Why these: the record task never waits for the modem (PG-p19) and
// loops every 100 ms - 2 min is far above any normal step. The net and cell tasks wait for the modem: AT waits feed
// (CellLink::waitFor); the PPP dial / up waits are 30 s each (cellmodem.cpp pppDial), the UDP receive 3 s, an SMS send
// up to 5 + 60 s holds the modem lock; CellLink::start() lasts minutes without coverage, but its parts feed or are short.
#define WDT_RECORD_MS (120UL * 1000UL)
#define WDT_NET_MS    (180UL * 1000UL)
#define WDT_CELL_MS   (180UL * 1000UL)

static void recordTask(void*)
{
  uint32_t last = 0;
  wdtRegister(WDT_RECORD, WDT_RECORD_MS);
  for (;;) {
    wdtTestPoint(WDT_RECORD);
    wdtFeed(WDT_RECORD, "engine");
    engineTick();
    uint32_t every = recordEveryMs();
    if (!last || millis() - last >= every || s_recNow) {
      last = millis();
      wdtFeed(WDT_RECORD, "makeRecord");
      makeRecord();
      s_recNow = false;
    }
    wdtFeed(WDT_RECORD, "wait");
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// PG-p1 (2.11.2026): (b) data session not back within 15 min -> modem restart; NAVRH 9: also 3 failed PPP
// recoveries in a row (OVMS s_netloss_retry_limit = 3, ovms_cellular.cpp:55, 721-751); (c, PG-p4) on the modem
// and no server answer (ACK / reply / ping) for 15 min -> network check (asked by netTask, done here):
// internet works = the server's side, no restart; internet down = restart, again at the earliest in 60 min
#define CELL_NET_RESTART_MS 900000UL
#define CELL_ACK_RESTART_MS 900000UL
#define CELL_ACK_RESTART_GAP_MS 3600000UL
#define CELL_PPP_RETRY_MS 30000UL      // OVMS gsmpppos.cpp:175-179: PPP reconnect after 30 s
#define CELL_PPP_RETRIES 3
static volatile bool s_cellRestartReq, s_netCheckReq;
static char s_cellRestartWhy[40];

// PG-p4: one line - where does the link break? NAVRH 9: the modem's own AT+CPING / AT+CDNSGIP are gone with
// the AT data path; the same questions through lwIP over PPP: DNS of google.com and of our server, a TCP
// connection to 8.8.8.8:53 and 1.1.1.1:53 (TCP instead of ICMP ping: lwIP has no ping in our code)
static bool tcpOk(const char* ip, uint16_t port)
{
  NetworkClient c;
  IPAddress a;                                   // 27.11.2026: an IP literal, never through Arduino hostByName (netlink.cpp)
  bool ok = a.fromString(ip) && c.connect(a, port, 5000);
  c.stop();
  return ok;
}

static bool netCheck()
{
  s_cell.makeDefault();                          // the check goes over PPP
  bool t8 = tcpOk("8.8.8.8", 53);
  bool t1 = tcpOk("1.1.1.1", 53);
  IPAddress a;
  // 27.11.2026: nbResolveNow (lwIP getaddrinfo), not WiFi.hostByName - see netlink.cpp lwipResolve (PANIC J0 b48)
  bool dns = nbResolveNow("google.com", a);
  bool sdns = nbResolveNow(SERVER_HOST, a);
  char m[57];
  snprintf(m, sizeof(m), "NETCHK tcp8=%d tcp1=%d dns=%s srv_dns=%s ppp=%d", t8 ? 1 : 0, t1 ? 1 : 0,
           dns ? "ok" : "err", sdns ? "ok" : "err", s_cell.up() ? 1 : 0);
  statusLine(m);
  if (s_cell.udpDiag) s_cell.udpDiag(m);           // also over HTTPS (OTA server log) when that works
  return t8 || t1 || dns;
}

// ---- PG-p8 (2.11.2026): SMS channel - works with the registration only, no data session needed ----------
// Settings (FleetNest command or web): SMS_ALLOW=<num>[,<num>[,<num>]] (the first = the car's owner) and
// optional SMS_PIN=<4-8 chars> (a code in the text, not the SIM PIN); while SMS_ALLOW is empty no SMS command
// is accepted. SMS from an allowed number ("<PIN> " in front when a PIN is set): "STAV" | "CELL RESTART" |
// "OTA" | "SMS <number> <text>" (the box sends <text> to <number>; SMS from that number in the next 15 min
// are forwarded to the one who asked - e.g. 900 "DATA MR STAV" of 4ka). FleetNest / web: SMS=<number>,<text>
// ('_' = space; answers into a status line). Every received SMS: status line + SD, then deleted from the
// SIM. A wrong PIN gets no answer (no cost, nothing to guess from).
// Data outage: the modem answers, registered, no server answer for 30 min -> one SMS to the owner (the first
// SMS_ALLOW number), at most once per 24 h.
#define SMS_POLL_MS 60000UL
#define SMS_FWD_MS  900000UL
#define SMS_OUTAGE_MS 1800000UL
static char s_smsAllow[64], s_smsPin[12];
// PG260 (16.11.2026, Vojtech on the 20:41 test SMS "pise sa box cislo, treba SPZ"): the car's name in the SMS
// to the owner. The box knows only its own id; FleetNest sends SMS_NAME=<plate> (NVS, survives sleep + restart).
static char s_smsName[17];
// Vojtech 16.11. "Lepsie vzdy znacka": every SMS of the box starts with the plate (the box id until SMS_NAME is set)
#define SMS_WHO (s_smsName[0] ? s_smsName : devid)
static char s_smsReqNum[24], s_smsReqText[120];
static volatile bool s_smsReq;
static char s_fwdFrom[24], s_fwdTo[24];       // forward SMS from s_fwdFrom to s_fwdTo until s_fwdUntil
static uint32_t s_fwdUntil;

static void smsLoad()
{
  size_t l = sizeof(s_smsAllow);
  if (nvs_get_str(nvs, "SMS_ALLOW", s_smsAllow, &l) != ESP_OK) s_smsAllow[0] = 0;
  l = sizeof(s_smsPin);
  if (nvs_get_str(nvs, "SMS_PIN", s_smsPin, &l) != ESP_OK) s_smsPin[0] = 0;
  l = sizeof(s_smsName);
  if (nvs_get_str(nvs, "SMS_NAME", s_smsName, &l) != ESP_OK) s_smsName[0] = 0;
}

// PG214 (14.11.2026, FleetNest FN168, Vojtech "214 ano"): the box reports its own SMS settings. Why: FleetNest knew
// the allowed numbers and the PIN only from its own last command; they can be changed on the box's web page too, and
// the NestApp (FN166: SMS command from the admin's phone) would then send a wrong PIN - the box stays silent.
// Two status lines (one would not fit the 56 characters of statusLine()), each after every boot / wake and after
// every change of its value, from wherever:
//   SMS CFG allow=<n1>,<n2>,<n3> | - (none) | ? (does not fit - never cut: a cut number would look allowed)
//   SMS CFG pin=<16 hex> | set (PIN set, the box has no OTA token) | - (no PIN)
// The PIN itself is never sent or logged: 16 hex = the first 8 bytes of HMAC-SHA256, key = the OTA token (ASCII),
// message "SMSPIN:" + PIN. Check value (FleetNest test): token 32 x 'o', PIN "Ab12" -> 075eb417723fd232.
#include <mbedtls/md.h>
const char* otaTokenForHmac();                 // ota.cpp - used here only, never printed
#define SMSCFG_ALLOW 1
#define SMSCFG_PIN   2
void telemetrySmsCfgReport(int what)
{
  char m[57];
  if (what & SMSCFG_ALLOW) {
    int n = snprintf(m, sizeof(m), "SMS CFG allow=%s", s_smsAllow[0] ? s_smsAllow : "-");
    if (n >= (int)sizeof(m)) snprintf(m, sizeof(m), "SMS CFG allow=?");
    statusLine(m);
  }
  if (what & SMSCFG_PIN) {
    const char* tok = otaTokenForHmac();
    if (!s_smsPin[0]) snprintf(m, sizeof(m), "SMS CFG pin=-");
    else if (!tok[0]) snprintf(m, sizeof(m), "SMS CFG pin=set");
    else {
      char msg[24];
      int ml = snprintf(msg, sizeof(msg), "SMSPIN:%s", s_smsPin);
      uint8_t h[32] = {};
      bool ok = mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), (const uint8_t*)tok, strlen(tok),
                                (const uint8_t*)msg, ml, h) == 0;
      memset(msg, 0, sizeof(msg));
      if (!ok) snprintf(m, sizeof(m), "SMS CFG pin=set");
      else snprintf(m, sizeof(m), "SMS CFG pin=%02x%02x%02x%02x%02x%02x%02x%02x", h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7]);
    }
    statusLine(m);
  }
}

static bool smsNumberOk(const char* n)        // digits, a leading '+', 3-20 chars
{
  int len = strlen(n);
  if (len < 3 || len > 20) return false;
  for (int i = 0; i < len; i++) if (!isdigit((unsigned char)n[i]) && !(i == 0 && n[i] == '+')) return false;
  return true;
}

// the same number in +421... / 0... form: the last 9 digits (short numbers as they are)
static bool smsSameNumber(const char* a, const char* b)
{
  int la = strlen(a), lb = strlen(b);
  if (la < 9 || lb < 9) return !strcmp(a, b);
  return !strcmp(a + la - 9, b + lb - 9);
}

static bool smsAllowed(const char* from)
{
  if (!s_smsAllow[0]) return false;
  char list[64];
  snprintf(list, sizeof(list), "%s", s_smsAllow);
  for (char* t = strtok(list, ","); t; t = strtok(nullptr, ",")) if (smsSameNumber(t, from)) return true;
  return false;
}

// SMS_ALLOW= / SMS_PIN= / SMS= from FleetNest or the web; the answer text into out
void telemetrySmsSetting(const char* cmd, char* out, int cap)
{
  if (!strncmp(cmd, "SMS_ALLOW=", 10)) {
    char list[64];
    snprintf(list, sizeof(list), "%s", cmd + 10);
    char chk[64];
    snprintf(chk, sizeof(chk), "%s", list);
    int n = 0;
    bool ok = true;
    for (char* t = strtok(chk, ","); t; t = strtok(nullptr, ",")) { n++; ok = ok && smsNumberOk(t); }
    if (!ok || n > 3) { snprintf(out, cap, "CMD SMS_ALLOW ERR numbers"); return; }
    nvs_set_str(nvs, "SMS_ALLOW", list); nvs_commit(nvs);
    smsLoad();
    snprintf(out, cap, "CMD SMS_ALLOW OK n=%d", n);
    telemetrySmsCfgReport(SMSCFG_ALLOW);
  } else if (!strncmp(cmd, "SMS_NAME=", 9)) {     // PG260: <plate>, A-Z a-z 0-9 space -, up to 16; empty = the box id
    const char* p = cmd + 9;
    int len = strlen(p);
    bool ok = len <= 16;                        // 16: the SMS text must stay one 160-char GSM message
    for (int i = 0; ok && i < len; i++) ok = isalnum((unsigned char)p[i]) || p[i] == ' ' || p[i] == '-';
    if (!ok) { snprintf(out, cap, "CMD SMS_NAME ERR A-Z 0-9 - max 16"); return; }
    nvs_set_str(nvs, "SMS_NAME", p); nvs_commit(nvs);
    smsLoad();
    snprintf(out, cap, "CMD SMS_NAME OK %s", len ? s_smsName : "-");
  } else if (!strncmp(cmd, "SMS_PIN=", 8)) {
    const char* p = cmd + 8;
    int len = strlen(p);
    bool ok = len == 0 || (len >= 4 && len <= 8);
    for (int i = 0; ok && i < len; i++) ok = isalnum((unsigned char)p[i]);
    if (!ok) { snprintf(out, cap, "CMD SMS_PIN ERR 4-8 a-z 0-9"); return; }
    nvs_set_str(nvs, "SMS_PIN", p); nvs_commit(nvs);
    smsLoad();
    snprintf(out, cap, len ? "CMD SMS_PIN OK" : "CMD SMS_PIN OFF");   // never echoed
    telemetrySmsCfgReport(SMSCFG_PIN);
  } else if (!strncmp(cmd, "SMS=", 4)) {
    const char* c = strchr(cmd + 4, ',');
    char num[24];
    snprintf(num, sizeof(num), "%.*s", c ? (int)(c - cmd - 4) : 0, cmd + 4);
    if (!c || !smsNumberOk(num) || !c[1]) { snprintf(out, cap, "CMD SMS ERR"); return; }
    char text[sizeof(s_smsReqText)];
    snprintf(text, sizeof(text), "%s", c + 1);
    for (char* p = text; *p; p++) if (*p == '_') *p = ' ';
    // PG-p9: the server may resend a command (lost UDP) - the same number + text within 10 min = sent once
    static char lastNum[24], lastText[sizeof(s_smsReqText)];
    static uint32_t lastAt;
    if (lastAt && millis() - lastAt < 600000UL && !strcmp(lastNum, num) && !strcmp(lastText, text)) {
      snprintf(out, cap, "CMD SMS queued (repeat ignored)");
      return;
    }
    if (s_smsReq) { snprintf(out, cap, "CMD SMS ERR busy"); return; }
    snprintf(lastNum, sizeof(lastNum), "%s", num);
    snprintf(lastText, sizeof(lastText), "%s", text);
    lastAt = millis();
    snprintf(s_smsReqNum, sizeof(s_smsReqNum), "%s", num);
    snprintf(s_smsReqText, sizeof(s_smsReqText), "%s", text);
    s_fwdTo[0] = 0;                              // the answer goes into a status line, not forwarded
    snprintf(s_fwdFrom, sizeof(s_fwdFrom), "%s", num);
    s_smsReq = true;
    snprintf(out, cap, "CMD SMS queued");
  }
}

static void smsStatusLine(const char* tag, const char* from, const char* text)
{
  char full[200];
  snprintf(full, sizeof(full), "%s %s: %s", tag, from, text);
  logNetEvent(full);                             // the whole text on SD
  char m[57];
  snprintf(m, sizeof(m), "%s", full);            // FleetNest: up to 3 lines of 56
  statusLine(m);
  int n = strlen(full);
  for (int at = 56; at < n && at < 168; at += 56) { snprintf(m, sizeof(m), "%s", full + at); statusLine(m); }
}

static void smsSendLogged(const char* num, const char* text)
{
  bool ok = s_cell.smsSend(num, text);
  char m[57];
  snprintf(m, sizeof(m), "SMS OUT %s %s", num, ok ? "ok" : "ERR");
  statusLine(m);
  logNetEvent(m);
}

// one received SMS: a command from an allowed number, a forwarded answer, or only logged
// PG155: SMS "RESTART" restarts the whole box this much later. Why 10 s: the answer (PG195: a status line) and
// the status line "SMS RESTART in 10 s" goes into a record (one per record, records every 1-5 s while awake) and
// so into the delivery queue, which survives the restart (txqueue.cpp) - else nothing would say why the box restarted.
#define SMS_RESTART_DELAY_MS 10000UL
static volatile uint32_t s_smsRestartAt;
void prepareRestart(const char* why);   // main.cpp

static void smsHandle(const char* from, const char* text)
{
  if (s_fwdUntil && millis() < s_fwdUntil && smsSameNumber(from, s_fwdFrom)) {
    smsStatusLine("SMS IN", from, text);   // PG195: to the server only - no SMS back to the sender of the command
    return;
  }
  bool allowed = smsAllowed(from);
  int pl = strlen(s_smsPin);
  if (pl) pl++;                                  // "<PIN> "
  if (!allowed || (pl && (strncmp(text, s_smsPin, pl - 1) || text[pl - 1] != ' '))) {
    smsStatusLine(allowed ? "SMS IN badpin" : "SMS IN", from, allowed ? "-" : text);   // a wrong PIN is not echoed
    return;
  }
  const char* c = text + pl;
  char m[57];
  snprintf(m, sizeof(m), "SMS CMD %s: %.30s", from, c);
  statusLine(m);
  logNetEvent(m);
  // PG195 (13.11.2026, FleetNest FN161 + Vojtech): the answer to an SMS command goes to the server as status lines
  // "SMS ANS <number>: <answer>" (FleetNest shows them; the command will come from the Android NestApp, which does not
  // read answers). Only STAV is also answered by SMS: it is asked exactly when the data is down, the status line would
  // arrive only after the data is back. SMS the box still sends: STAV answer, the 30 min data outage alert, and
  // "SMS <number> <text>" / FleetNest SMS= to <number>.
  bool bySms = false;
  char reply[160];
  if (!strncasecmp(c, "STAV", 4)) {
    bySms = true;
    char net[40];
    s_cell.netInfo(net, sizeof(net));
    snprintf(reply, sizeof(reply), "%s fw %s %s rssi=%d data=%s q=%lu gps=%.5f,%.5f %s", SMS_WHO, FW_BUILD_STR, net,
             s_cell.rssi(), s_cell.up() ? "up" : "DOWN", (unsigned long)txqPending(), fixGet().lat, fixGet().lng,
             s_engineOn ? "engine" : "off");
  } else if (!strncasecmp(c, "CELL RESTART", 12)) {
    strcpy(s_cellRestartWhy, "SMS");
    s_cellRestartReq = true;
    snprintf(reply, sizeof(reply), "%s CELL RESTART ok", SMS_WHO);
  } else if (!strncasecmp(c, "RESTART", 7)) {   // PG155: the whole box (CELL RESTART = the modem only)
    s_smsRestartAt = millis() + SMS_RESTART_DELAY_MS;
    if (!s_smsRestartAt) s_smsRestartAt = 1;
    statusLine("SMS RESTART in 10 s");
    snprintf(reply, sizeof(reply), "%s RESTART in 10 s", SMS_WHO);
  } else if (!strncasecmp(c, "OTA", 3)) {
    otaRequest();
    snprintf(reply, sizeof(reply), "%s OTA check ok", SMS_WHO);
  } else if (!strncasecmp(c, "WIFI", 4)) {      // PG205: a phone hotspot away from the known places
    wifiRequest(true);
    snprintf(reply, sizeof(reply), "%s WIFI search 30 min", SMS_WHO);
  } else if (!strncasecmp(c, "SMS ", 4)) {
    char num[24];
    const char* sp = strchr(c + 4, ' ');
    snprintf(num, sizeof(num), "%.*s", sp ? (int)(sp - c - 4) : 0, c + 4);
    if (!sp || !smsNumberOk(num) || !sp[1]) {
      snprintf(reply, sizeof(reply), "%s SMS ERR: <PIN> SMS <cislo> <text>", SMS_WHO);
    } else {
      smsSendLogged(num, sp + 1);
      snprintf(s_fwdFrom, sizeof(s_fwdFrom), "%s", num);
      snprintf(s_fwdTo, sizeof(s_fwdTo), "%s", from);
      s_fwdUntil = millis() + SMS_FWD_MS;
      snprintf(reply, sizeof(reply), "%s SMS to %s sent, answers to the server 15 min", SMS_WHO, num);
    }
  } else {
    snprintf(reply, sizeof(reply), "%s ? STAV | CELL RESTART | RESTART | OTA | WIFI | SMS <cislo> <text>", SMS_WHO);
  }
  smsStatusLine("SMS ANS", from, reply);
  if (bySms) smsSendLogged(from, reply);
}

// cellTask: a queued SMS= and the SIM's received SMS (every minute; the modem answers AT)
static void smsTick()
{
  static uint32_t lastPoll;
  // NAVRH 9: no otaBusy() any more - the OTA download goes over PPP (port 2), SMS over port 4
  if (!s_cellOn || s_standby || !s_cell.alive_()) return;
  if (s_smsReq) {
    smsSendLogged(s_smsReqNum, s_smsReqText);
    s_fwdUntil = millis() + SMS_FWD_MS;
    s_smsReq = false;
    lastPoll = 0;
  }
  // PG260: low battery at the parked report -> the owner (first SMS_ALLOW number); standby waits for this
  static uint32_t battTry;
  char bsms[160];
  if (standbyBattPending(bsms, sizeof(bsms), SMS_WHO) && millis() - battTry >= 5000) {
    battTry = millis();
    if (!s_smsAllow[0]) standbyBattSmsDone();      // no owner number: the status line only
    else {
      char net[40];
      s_cell.netInfo(net, sizeof(net));
      if (strstr(net, " home") || strstr(net, " roam")) {   // SMS needs the registration
        char owner[24];
        snprintf(owner, sizeof(owner), "%.*s", (int)strcspn(s_smsAllow, ","), s_smsAllow);
        smsSendLogged(owner, bsms);
        standbyBattSmsDone();
      }
    }
  }
  if (lastPoll && millis() - lastPoll < SMS_POLL_MS) return;
  lastPoll = millis();
  char from[24], text[170];
  for (int i = 0; i < 5 && s_cell.smsTake(from, sizeof(from), text, sizeof(text)); i++) smsHandle(from, text);
  if (s_fwdUntil && millis() >= s_fwdUntil) s_fwdUntil = 0;
  // data outage -> the owner
  static uint32_t aliveSince, lastAlert;
  if (!aliveSince) aliveSince = millis();
  uint32_t ref = (int32_t)(s_client.lastSyncTime - aliveSince) > 0 ? s_client.lastSyncTime : aliveSince;
  if (s_smsAllow[0] && millis() - ref > SMS_OUTAGE_MS && (!lastAlert || millis() - lastAlert > 86400000UL)) {
    char net[40];
    s_cell.netInfo(net, sizeof(net));
    if (strstr(net, " home") || strstr(net, " roam")) {   // SMS needs the registration
      lastAlert = millis();
      char owner[24], m[160];
      snprintf(owner, sizeof(owner), "%.*s", (int)strcspn(s_smsAllow, ","), s_smsAllow);
      snprintf(m, sizeof(m), "%s BEZ DAT %lu min: %s rssi=%d data=%s q=%lu gps=%.5f,%.5f fw %s", SMS_WHO,
               (unsigned long)((millis() - ref) / 60000), net, s_cell.rssi(), s_cell.up() ? "up" : "DOWN",
               (unsigned long)txqPending(), fixGet().lat, fixGet().lng, FW_BUILD_STR);
      statusLine("SMS ALERT no data 30 min");
      smsSendLogged(owner, m);
    }
  }
}

// the modem: started when CELL=1, again every 5 min after a failure
static void cellTask(void*)
{
  uint32_t lastTry = 0;
  uint32_t lostAt = 0, lastReopen = 0, tries = 0, ackRestartAt = 0;
  wdtRegister(WDT_CELL, WDT_CELL_MS);
  for (;;) {
    wdtTestPoint(WDT_CELL);
    wdtFeed(WDT_CELL, "loop");
    if (s_smsRestartAt && (int32_t)(millis() - s_smsRestartAt) >= 0) {   // PG155: SMS RESTART, the line went out
      prepareRestart("SMS RESTART");
      esp_restart();
    }
    if (s_cellOn && !crashLoopCellOff() && !s_cellUp && !s_standby && (!lastTry || millis() - lastTry > 300000UL)) {
      wdtFeed(WDT_CELL, "start");
      lastTry = millis();
      logNetEvent("CELL START");
      s_cell.setApn(nbApnPick(nvs, s_apn));   // a server APN= is tried first (nbapn.h)
      s_cellUp = s_cell.start();
      // NAVRH 9: "PPP failed" (registered, no data session) = the APN's fault, as "NETOPEN failed" before
      if (!s_cellUp && !strncmp(s_cell.status(), "PPP failed", 10)) { nbApnAfterLogin(nvs, false); loadApn(); }
      char m[120];
      snprintf(m, sizeof(m), "CELL %s apn_profile=%s", s_cell.status(), s_cell.storedApn());
      logNetEvent(m);
      snprintf(m, sizeof(m), "CELL %.24s mux=%d gps=%c/%d st=%d/%us", s_cell.status(), s_cell.muxOn() ? 1 : 0,
               s_cell.gpsMode(), s_cell.gpsStartOk() ? 1 : 0, s_cell.startStep(),
               (unsigned)(s_cell.startMs() / 1000));   // p79: power key step / seconds
      statusLine(m);                             // p69: visible in FleetNest (Stav zariadenia)
      cellStartErr(s_cellUp, s_cell.status());   // PG149
    }
    if ((!s_cellOn || crashLoopCellOff()) && s_cellUp) { s_cellUp = false; s_cell.stop(); logNetEvent("CELL OFF"); }   // PG358
    if (s_cellUp && s_cell.muxDead()) {           // p69: no good CMUX frame for 3 min (OVMS) -> restart
      s_cellUp = false;
      logNetEvent("CELL CMUX dead - restart");
      statusLine("CELL CMUX dead - restart");
      s_cell.stop();
      lastTry = 0;
    }
    // NAVRH 9 (as OVMS NetMode -> NetLoss): PPP lost its IP (lwIP status, +PPPD: DISCONNECTED, NO CARRIER) or
    // the registration is gone -> close PPP, AT+CGATT=0, registered? -> dial again; every 30 s, 3 failures in a
    // row -> modem power cycle; and as PG-p1 (b): no data session for 15 min -> restart as well
    static uint32_t regAt;
    if (s_cellUp && !s_cell.pppLost() && s_cell.up() && millis() - regAt >= 30000UL) {   // OVMS polls every 30 s
      regAt = millis();
      if (!s_cell.registered() && !lostAt) {
        statusLine("CELL REG LOST");
        lostAt = millis();
        lastReopen = 0;
        tries = 0;
      }
    }
    if (s_cellUp && (s_cell.pppLost() || lostAt)) {
      char m[57];
      if (!lostAt) {
        lostAt = millis();
        lastReopen = 0;
        tries = 0;
        snprintf(m, sizeof(m), "CELL PPP LOST err=%d", s_cell.pppErr());
        statusLine(m);
      }
      if (!lastReopen || millis() - lastReopen >= CELL_PPP_RETRY_MS) {
        lastReopen = millis();
        tries++;
        if (s_cell.netRecover()) {
          snprintf(m, sizeof(m), "CELL PPP OK after %lus tries=%lu ip=%s", (unsigned long)((millis() - lostAt) / 1000),
                   (unsigned long)tries, s_cell.ip());
          statusLine(m);
          lostAt = 0;
          errOk("CELL", "ppp");               // PG149: a failed start before, the session is back
        } else if (tries >= CELL_PPP_RETRIES) {
          snprintf(s_cellRestartWhy, sizeof(s_cellRestartWhy), "PPP %lu tries", (unsigned long)tries);
          s_cellRestartReq = true;
        }
      }
      if (lostAt && millis() - lostAt > CELL_NET_RESTART_MS) {   // PG-p1 (b)
        strcpy(s_cellRestartWhy, "no data session 15 min");
        s_cellRestartReq = true;
      }
    }
    // PG-p4 (c): the server did not answer for 15 min - where is the problem?
    if (ackRestartAt && (int32_t)(s_client.lastSyncTime - ackRestartAt) > 0) ackRestartAt = 0;   // answers again
    if (s_netCheckReq) {
      s_netCheckReq = false;
      if (s_cellUp && s_cell.up()) {
        if (netCheck()) {
          statusLine("SERVER NO ANSWER internet ok");
        } else if (!ackRestartAt || millis() - ackRestartAt >= CELL_ACK_RESTART_GAP_MS) {
          ackRestartAt = millis();
          strcpy(s_cellRestartWhy, "no internet");
          s_cellRestartReq = true;
        } else {
          statusLine("NO INTERNET restart waits (60 min)");
        }
      }
    }
    if (s_cellUp && s_cellRestartReq) {
      char m[57];
      snprintf(m, sizeof(m), "CELL RESTART %s", s_cellRestartWhy);
      statusLine(m);
      logNetEvent(m);
      s_cellUp = false;
      s_cell.stop();
      lastTry = 0;                                   // started again right away (then every 5 min as before)
      lostAt = 0;
      s_cellRestartReq = false;
    } else if (!s_cellUp) {
      s_cellRestartReq = false;                      // nothing to restart
    }
    // PG-p19 (3.11.2026): the modem values the record takes - the record never asks the modem itself
    // (see s_fix). A busy modem (OTA download, CMUX) only delays these readings here, never a record.
    if (s_cellOn && !s_standby) {
      GnssFix g;
      if (s_cell.gnssPushed(&g) < 0 && s_cell.gnss(&g)) { fixSet(g); ttffCheck(); }   // no NMEA: the AT query
    }
    static uint32_t lastCsq;
    if (s_cellUp && !s_standby && (!lastCsq || millis() - lastCsq >= CSQ_EVERY_MS)) {
      lastCsq = millis();
      int q = s_cell.rssi();
      if (q) { s_csq = q; s_csqAt = millis(); }
      dbgout.printf("[CELL] csq=%d dBm ppp=%d mux_err=%lu\n", q, s_cell.up() ? 1 : 0, (unsigned long)s_cell.muxErrors());   // CD7 C
    }
    wdtFeed(WDT_CELL, "sms");
    smsTick();                                       // PG-p8
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// the net task (v1F telemetry(): delivery part)
// ---- PG164 (12.11.2026): WiFi without internet -> the data over the modem ----------------------------------------
// Why (master 6e6128e, bench U9K2M3J0 12.11.2026 11:16-11:26): the router blocked the box's traffic but kept it on
// NTLIRIS with its IP: the box stayed on WiFi ("ERR NET open WIFI", "ERR NET connect WIFI"), the modem was online and unused, 10 min of
// data waited (sent later from SD, REPLAY sent=807). Before, the modem was used only when WiFi was not joined at all.
// A WiFi restart would not help where the network gives an IP but has no internet (a hotspot without data): the box
// gets the IP again and stays - agreed design (Vojtech 12.11.2026, PG164):
//  - 2 failed logins in a row on WiFi (connect(): 3 attempts each) with the modem online -> this access point (BSSID)
//    is marked: the data, OTA and the UDP diag go over the modem; WiFi stays joined (the local web works);
//  - after WIFI_BAD_MS of normal running: the mark is dropped = one new try on WiFi;
//  - every new WiFi join drops it (arriving at a depot after a drive: WiFi is tried at once), except in the parked
//    report boot on the same access point: the report has 60 s for its delivery (STANDBY_REPORT_SEND_S), the 2 logins
//    take ~1 min - so the mark lives in RTC memory over the deep sleep;
//  - without the modem online the WiFi is used anyway (nothing better).
//  PG204 (13.11.2026): with the modem online the new try is not a move of the data any more but one test packet
//  through WiFi (WifiLink::probe, netlink.cpp - why there): the data stays on the modem until the server answered
//  over WiFi. The same on a new join while the modem is online (arriving at a depot on the modem): WiFi takes the
//  data only after the answer. No answer = marked for the next 30 min, "ERR NET wifi-nointernet" as before.
//  a3: the modem data is PPP (lwIP), the route + DNS follow lwIP's default netif - netTask makes PPP the default on the
//  switch (CellLink::makeDefault) and keeps it so while it uses the modem with WiFi still joined (see netTask).
#define WIFI_BAD_MS     (30UL * 60UL * 1000UL)
#define WIFI_BAD_LOGINS 2
RTC_DATA_ATTR static uint8_t s_wifiBadBssid[6];
RTC_DATA_ATTR static bool s_wifiBadSet;
static volatile bool s_wifiBad;               // the mark holds for the access point joined now
static uint32_t s_wifiBadAt;
static uint8_t s_wifiLoginFails;
static bool s_wifiProbe;                      // PG204: a new join with the modem online - ask WiFi at once
// PG228 (14.11.2026, Vojtech "228 ok") + PG240 (14.11.2026, Vojtech "pg240 ano"): while the data goes over WiFi with
// the modem online, a WiFi where the server is silent for WIFI_SILENT_MS while packets wait for their answer is
// marked at once (data back to the modem), not after 2 failed logins. PG228 watched only the first 2 min after the
// move; bench 14.11. 21:07 (MAC blocked on a WiFi used for hours) took 6 min again, records up to 350 s late.
// 30 s, not 20 (Vojtech): a short hiccup of the WiFi must not move the data; 30 s = almost 4 unanswered packets of
// TXQ_ACK_TIMEOUT_MS 8 s. A marked WiFi is asked again every WIFI_PROBE_MS (one PG204 test packet, the data stays
// on the modem), so after an internet outage of a few minutes the data is back on WiFi within 2 min, not 30. Why: bench U9K2M3J0 14.11.2026 15:58 (MAC blocked, the
// router let the box in for ~1 s): the PG204 probe and the login worked, then WiFi went dead; the 2-login rule
// took 6 min, 334 records arrived up to 350 s late. 20 s = more than 2 ACK timeouts (TXQ_ACK_TIMEOUT_MS 8 s) - a
// working link answers every packet within ~1 s (bench). Only with packets in flight: a parked box with nothing
// to send is not "silent".
#define WIFI_SILENT_MS 30000UL
#define WIFI_PROBE_MS  120000UL

static bool bssidNow(uint8_t out[6])
{
  if (WiFi.status() != WL_CONNECTED) return false;
  uint8_t* b = WiFi.BSSID();
  if (!b) return false;
  memcpy(out, b, 6);
  return true;
}

// 27.11.2026 (Vojtech "1 áno"): the server is silent through WiFi - where do the data go? The question is not "is
// there internet" (a network can have internet and still block our UDP port, a captive portal, its DNS without our
// server, or the server itself is down) but "does the server answer through the modem". One ping packet (~100 B)
// from the PPP address (nbUdpProbe, lwIP source routing as PG204). Answer over the modem = the way through this WiFi
// is bad -> mark it (data on the modem, WiFi asked again every WIFI_PROBE_MS). No answer over the modem either = the
// server is down, not the WiFi -> stay on WiFi, the data wait in the queue (kept, not lost). The internet test
// (1.1.1.1 / 8.8.8.8 over WiFi) only goes into the status line: "WiFi dead" vs "only the way to the server".
// Why: J0 27.11. 14:00 a slow sniff upload on uLTD_ext was taken for "no internet" (server silent 51 s) and the
// first fix (internet decides) would have kept the data on a WiFi that blocks the server.
// true = mark the WiFi. by = which place asks (probe / silent / logins), in the status line.
static bool wifiServerBad(const char* by)
{
  if (!(s_cellUp && s_cell.up())) return false;   // nowhere else to go - WiFi stays
  // a "both silent" answer holds WIFI_PROBE_MS: with the server down the logins (every ~20 s) and the silence check
  // (30 s) would ask the modem + the internet (up to ~14 s of netTask) and write a status line every time
  static uint32_t bothAt;
  if (bothAt && millis() - bothAt < WIFI_PROBE_MS) return false;
  bothAt = 0;
  IPAddress me;
  int got = 0;
  static char ans[RECV_BUF_SIZE];
  if (me.fromString(s_cell.ip())) {
    // PG354 (28.11.2026, Vojtech "354 áno"): the server's name never resolved yet (a start right on a WiFi whose DNS
    // does not know it) - resolved once through the modem: route + DNS to PPP for the query only, then back. Safe for
    // the WiFi TCP of a sniff upload: a connected pcb is routed by its own (WiFi) address (source routing hook).
    IPAddress srv;
    if (!nbResolve(SERVER_HOST, srv)) {
      s_cell.makeDefault();
      nbResolveForget();
      nbResolve(SERVER_HOST, srv);
      WifiLink::makeDefault();
    }
    char pkt[160];
    int n = s_client.eventPacket(EVENT_PING, pkt, sizeof(pkt));
    got = nbUdpProbe((uint32_t)me, SERVER_HOST, SERVER_PORT, pkt, n, ans, sizeof(ans) - 1);
    if (got > 0) s_client.inboundData(ans, got);  // the answer may carry a waiting command
  }
  bool inet = WifiLink::internetOk();
  char m[72];
  if (got > 0) snprintf(m, sizeof(m), "NET wifi-noserver modem-ok inet=%d by %s", inet ? 1 : 0, by);
  else snprintf(m, sizeof(m), "NET server-silent both inet=%d by %s - stays on WiFi", inet ? 1 : 0, by);
  // PG352 (28.11.2026, Vojtech "352 áno"): the line only when the result changes - at a WiFi that blocks the server
  // (a hotel) the probe asks every 2 min = ~30 lines per hour before. The serial log keeps every one.
  static int lastRes = -1;
  int res = (got > 0 ? 2 : 0) | (inet ? 1 : 0);
  if (res != lastRes) statusLine(m);
  else nbout.println(m);
  lastRes = res;
  if (got <= 0) bothAt = millis();
  return got > 0;
}

// netTask, every pass: a new join and the end of the 30 min
static void wifiBadTick()
{
  static bool wasUp;
  uint8_t b[6];
  bool up = bssidNow(b);
  if (up && !wasUp) {                         // a new join
    s_wifiLoginFails = 0;
    bool same = s_wifiBadSet && !memcmp(b, s_wifiBadBssid, 6);
    if (same && standbyParkedBoot()) { s_wifiBad = true; s_wifiBadAt = millis(); }
    else if (s_cellUp && s_cell.up()) { s_wifiBad = true; s_wifiBadSet = false; s_wifiProbe = true; }   // PG204
    else { s_wifiBad = false; s_wifiBadSet = false; }
  }
  if (!up) s_wifiBad = false;                 // the mark (RTC) stays for the same access point
  wasUp = up;
  if (s_wifiBad && !standbyParkedBoot() && (s_wifiProbe || millis() - s_wifiBadAt >= WIFI_PROBE_MS)) {   // PG240
    s_wifiProbe = false;
    s_wifiLoginFails = 0;
    bool ok = true;                           // without the modem: WiFi is used anyway (2 failed logins mark it again)
    if (s_cellUp && s_cell.up()) {            // PG204: the data stays on the modem while WiFi is asked
      char pkt[160];
      static char ans[RECV_BUF_SIZE];
      int n = s_client.eventPacket(EVENT_PING, pkt, sizeof(pkt));
      int got = WifiLink::probe(SERVER_HOST, SERVER_PORT, pkt, n, ans, sizeof(ans) - 1);
      ok = got > 0;
      dbgout.printf("[NET] wifi probe %s\n", ok ? "answered" : "silent");   // CD7 E
      if (ok) s_client.inboundData(ans, got);   // the answer may carry a waiting command
      else if (up && !wifiServerBad("probe")) ok = true;   // 27.11.2026: the modem is silent too = the server
    }
    if (ok) {
      s_wifiBad = false;
      s_wifiBadSet = false;
    } else if (up) {
      memcpy(s_wifiBadBssid, b, 6);
      s_wifiBadSet = true;
      s_wifiBadAt = millis();
      errReport("NET", "wifi-nointernet");
    }
  }
}

static void wifiMarkBad()
{
  uint8_t b[6];
  if (!bssidNow(b)) return;
  memcpy(s_wifiBadBssid, b, 6);
  s_wifiBadSet = true;
  s_wifiBad = true;
  s_wifiBadAt = millis();
  s_wifiLoginFails = 0;
  errReport("NET", "wifi-nointernet");
}

static void wifiLoginResult(bool ok)
{
  if (ok) {
    s_wifiLoginFails = 0;
    errOk("NET", "wifi-nointernet", "wifi");  // "OK NET wifi", nothing unless it was marked
    return;
  }
  if (++s_wifiLoginFails < WIFI_BAD_LOGINS || !s_cellUp || !s_cell.up()) return;
  // 27.11.2026: 2 failed logins = the server is silent through WiFi - the modem decides (wifiServerBad)
  if (!wifiServerBad("logins")) {
    s_wifiLoginFails = 0;
    return;
  }
  wifiMarkBad();
}

// PG239 (main.cpp wifiTick): the joined network is marked "no internet" / this access point is the marked one
bool telemetryWifiMarked() { return s_wifiBad && WiFi.status() == WL_CONNECTED; }
bool telemetryWifiSkip(const uint8_t* b)
{
  // WIFI_PROBE_MS, not WIFI_BAD_MS: bench 14.11.2026 21:57 - PG239 left the hotspot Pocof7ultra (no internet) for the
  // blocked NTLIRIS, the hotspot was then skipped for 30 min although its internet came back at 21:56; the 2-min
  // probe of PG240 runs only while joined, so the box stayed on the modem. Now it is back in the scan after 2 min.
  return s_wifiBadSet && b && !memcmp(b, s_wifiBadBssid, 6) && millis() - s_wifiBadAt < WIFI_PROBE_MS;
}

// WiFi for the data (netTask, OTA, UDP diag): joined and not marked - or marked but the modem is not online
bool telemetryWifiForData() { return WiFi.status() == WL_CONNECTED && (!s_wifiBad || !s_cellUp || !s_cell.up()); }

static void netTask(void*)
{
  static char pkt[TXQ_PACKET_BUF];
  s_client.reset();
  NetLink* cur = nullptr;
  uint32_t linkSince = 0;
  wdtRegister(WDT_NET, WDT_NET_MS);
  for (;;) {
    wdtTestPoint(WDT_NET);
    wdtFeed(WDT_NET, "loop");
    // WiFi first, the modem when WiFi is not there (v1F: cellular fallback) or has no internet (PG164)
    wifiBadTick();
    NetLink* want = telemetryWifiForData() ? (NetLink*)&s_wifi : (s_cellUp && s_cell.up() ? (NetLink*)&s_cell : nullptr);
    if (want != cur) {
      if (cur) cur->close();
      s_client.login = false;
      cur = want;
      if (cur == &s_cell) s_cell.makeDefault();   // NAVRH 9: lwIP route + DNS to PPP (WiFi's DHCP had them)
      if (cur == &s_wifi) WifiLink::makeDefault();   // PG96: and back to WiFi's (netlink.cpp)
      linkSince = millis();
      s_client.setLink(cur);
      char m[40];
      snprintf(m, sizeof(m), "NET LINK %s", cur ? cur->name() : "none");
      nbout.println(m);
      logNetEvent(m);
      lastStep("%s", m);
    }
    if (!cur) {
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    if (cur == &s_wifi) WifiLink::restoreDns();   // PG96: PPP coming up overwrites the DNS (netlink.cpp)
    if (cur == &s_wifi && s_cellUp && s_cell.up()) {   // PG228 + PG240
      uint32_t now = millis();
      uint32_t heard = (int32_t)(s_client.lastSyncTime - linkSince) > 0 ? s_client.lastSyncTime : linkSince;
      static uint32_t askedAt;                     // the last silence the modem was asked about
      // signed: askedAt is set after the check, later than "now" - unsigned "now - askedAt" wrapped and the check
      // ran on every pass (J0 b53 27.11.2026 14:27: "NET wifi-silent internet-ok" 5x in 7 s)
      if (now - heard >= WIFI_SILENT_MS && txqInflight() > 0 && (!askedAt || (int32_t)(now - askedAt) >= (int32_t)WIFI_SILENT_MS)) {
        // 27.11.2026 (Vojtech „1 áno“): no server answer through WiFi - the server is asked through the modem
        // (wifiServerBad). Why: J0 27.11. 14:00 at the depot, a sniff upload running on the weak uLTD_ext (the TCP
        // upload got through), "WiFi silent 51 s" marked it no internet and moved the data to the modem.
        nbout.printf("[NET] WiFi silent %lu s - asking the server through the modem\n", (unsigned long)((now - heard) / 1000));
        bool bad = wifiServerBad("silent");
        askedAt = millis();
        if (bad) {
          wifiMarkBad();
          continue;                                // the next pass picks the modem
        }
      }
    }
    // PG164 + PG197: while the modem is the link, PPP is made lwIP's default route again every 10 s. Why: our PPP is a
    // raw lwIP pcb (pppapi_set_default), not an esp_netif - every esp_netif event of the WiFi station (it keeps trying
    // to join every 30 s) lets ESP-IDF pick the default interface anew among its own (esp_netif_lwip.c 334-345), and a
    // station joined without an IP takes it. Bench U9K2M3J0 13.11.2026 boot 28, MAC blocked on the router: UDP dead
    // 15:11-15:25 ("ERR NET udp x148") with PPP up, back only after NETCHK called makeDefault() (NEOVERENE that this
    // was the route - the times fit). Before PG197 only while WiFi.status() == WL_CONNECTED.
    if (cur == &s_cell) {
      static uint32_t lastDef;
      if (millis() - lastDef >= 10000) { lastDef = millis(); s_cell.makeDefault(); }
    }
    // PG-p1 (c): on the modem, session not reported lost, but no server answer for 15 min -> modem restart
    if (cur == &s_cell && s_cell.up()) {
      uint32_t ref = s_client.lastSyncTime;
      if ((int32_t)(linkSince - ref) > 0) ref = linkSince;   // the last answer on WiFi does not count
      if (millis() - ref > CELL_ACK_RESTART_MS) {
        s_netCheckReq = true;                        // PG-p4: cellTask checks the network, decides
        linkSince = millis();                        // the next check in 15 min (if still no answer)
      }
    }
    if (!s_client.login) {
      wdtFeed(WDT_NET, "login");
      bool ok = s_client.connect();
      if (cur == &s_wifi) wifiLoginResult(ok);   // PG164
      if (cur == &s_cell) { nbApnAfterLogin(nvs, ok); loadApn(); }   // a trial APN: kept on login, dropped after 2 failures
      if (!ok) { vTaskDelay(pdMS_TO_TICKS(10000)); continue; }
      nbout.printf("[NET] logged in as %s\n", devid);
      otaVerifyLoggedIn();                       // PG147: a new build is confirmed here
    }
    wdtFeed(WDT_NET, "packet");
    int n = txqNextPacket(pkt, sizeof(pkt), devid);
    if (n > 0) {
      wdtFeed(WDT_NET, "send");
      if (!s_client.transmit(pkt, n)) {
        txqSendFailed();
        s_client.connect(true);
      }
    }
    wdtFeed(WDT_NET, "inbound");
    for (int i = 0; i < 4; i++) s_client.inbound();
    wdtFeed(WDT_NET, "save");
    txqSave(false);
    txqAckFlush(false);                        // PG223
    // nothing heard for 2 min (no ACK, no reply): log in again (v1F "Poor connection")
    if (millis() - s_client.lastSyncTime > 120000UL) {
      wdtFeed(WDT_NET, "ping");
      if (!s_client.ping()) s_client.login = false;
    }
    if (n <= 0) vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void telemetryEarly() { txqEarlyInit(); }      // first thing in setup(): the PSRAM reserve

void telemetryBegin(uint32_t bootId, bool sdOk)
{
  if (s_gpsNext == 'H' || s_gpsNext == 'C' || s_gpsNext == 'N') s_cell.setGpsStart(s_gpsNext);   // p66, one boot
  s_gpsNext = 0;
  if (nvs_open("storage", NVS_READWRITE, &nvs) != ESP_OK) nbout.println("[NVS] storage not open");
  uint32_t r = 60;
  if (nvs_get_u32(nvs, "REC_S", &r) == ESP_OK && r >= 10) s_recS = r;
  char veh[8] = "K0";
  size_t vl = sizeof(veh);
  nvs_get_str(nvs, "VEH", veh, &vl);
  adcFactorLoad();                              // PG285: the 12 V calibration of this box
  carSetProfile(veh);
  size_t vinl = sizeof(s_vin);                // PG233: the last VIN read, for the login
  if (nvs_get_str(nvs, "VIN", s_vin, &vinl) != ESP_OK) s_vin[0] = 0;
  // PG279 (18.11.2026): no stored CELL = modem ON. Why: "off until CELL=1" came with the untested SIM7600 driver
  // (0abc565, 18.10.) and was never turned around after the modem was proven (PPP, J0 cell login + OTA 18.11.); a new
  // box (U9K2652Z, novy_box.py, install mode) had no cell and no GPS (the GNSS is in the modem) - a customer would get
  // a box without position. CELL=0 stored by a command is still kept.
  uint8_t c = 1;
  if (nvs_get_u8(nvs, "CELL", &c) != ESP_OK) c = 1;
  s_cellOn = c == 1;
  // APN of the home operator (4ka, as v1F CELL_APN "internet"); it stays the same in roaming -
  // only the visited network changes, the modem picks it. CELL_APN= overrides (stored).
  loadApn();
  smsLoad();                                     // PG-p8
  s_cell.setApn(s_apn);
  s_cell.begin();
  genDeviceID(devid);
  nbout.printf("[TEL] device ID %s\n", devid);
  txqBegin(bootId);
  profileBegin();                               // PG283: needs /spiffs (mounted by txqBegin)
  if (sdOk) {
    uint32_t last = 0;
    nvs_get_u32(nvs, "DATA_ID", &last);
    uint32_t id = s_log.begin(last);
    if (id) { nvs_set_u32(nvs, "DATA_ID", id); nvs_commit(nvs); }
    txqSetFile(id);
    // PG-p14 (3.11.2026, as v1F telelogger.ino 2056-2061): the boot number in every file - the delivery
    // queue's SD replay (RESEND) needs it to rebuild the records' identity; without it every record was
    // skipped (Peugeot file 137 never refilled)
    char bid[24];
    snprintf(bid, sizeof(bid), "BOOTID=%lu", (unsigned long)bootId);
    s_log.logEvent(bid);
    char ev[160], ri[100];
    snprintf(ev, sizeof(ev), "BOOT %lu ID=%s %s", (unsigned long)bootId, devid, bootResetInfo(ri, sizeof(ri)));
    s_log.logEvent(ev);
  } else {
    txqSetFile(0);
  }
  xTaskCreatePinnedToCore(recordTask, "record", 4096, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(netTask, "net", 8192, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(cellTask, "cell", 6144, nullptr, 2, nullptr, 1);
}

void telemetryKeepPosition(float lat, float lng);
void telemetryBeforeRestart()
{
  lpSave();                                    // PG232
  char st[220];
  txqStatus(st, sizeof(st));
  s_log.logEvent(st);
  txqAckFlush(true);                           // PG223: the marks in RAM to the card
  s_log.sync(3000);
  txqSave(true);
}

// READ command (nbread.h): run a waiting request on its bus; called from loop()
#if NB_PROBE   // CD6 (28.11.2026, Vojtech "CD6 áno"): PROBE + SCAN only in the env v2o_probe, never in the car build (rule 17)
// ---- p84 (28.10.2026): which ECUs the car has - every K0 diagnostic address (Diagbox DB, 52)
// gets 22 F0FE, on silence 22 F080; an answer or a refusal (NRC) = present. Web: PROBE=<bus>, PROBE?
static const uint16_t K0_ADDR[][2] = {{0x590,0x58F}, {0x5B0,0x5AF}, {0x5CA,0x5AA}, {0x6A1,0x681}, {0x6A2,0x682}, {0x6A6,0x686}, {0x6A8,0x688}, {0x6A9,0x689}, {0x6AA,0x68A}, {0x6AC,0x68C}, {0x6AD,0x68D}, {0x6AF,0x68F}, {0x6B4,0x694}, {0x6B5,0x695}, {0x6B6,0x696}, {0x6BA,0x69A}, {0x6BC,0x69C}, {0x6BD,0x69D}, {0x6C4,0x604}, {0x6C8,0x628}, {0x6E5,0x625}, {0x6E6,0x626}, {0x730,0x710}, {0x731,0x711}, {0x732,0x712}, {0x736,0x716}, {0x737,0x717}, {0x73C,0x71C}, {0x742,0x642}, {0x743,0x643}, {0x744,0x644}, {0x747,0x647}, {0x748,0x648}, {0x74A,0x64A}, {0x74D,0x64D}, {0x74F,0x64F}, {0x752,0x652}, {0x755,0x655}, {0x756,0x656}, {0x75D,0x65D}, {0x75F,0x65F}, {0x760,0x660}, {0x764,0x664}, {0x765,0x665}, {0x766,0x666}, {0x76C,0x66C}, {0x76D,0x66D}, {0x770,0x670}, {0x778,0x678}, {0x77B,0x67B}, {0x77C,0x67C}, {0x77F,0x67F}};
#define K0_ADDR_N (sizeof(K0_ADDR) / sizeof(K0_ADDR[0]))
// CD1 (28.11.2026, Vojtech "cd1 áno"): VW - every 11-bit UDS request address 0x700-0x77F (answer = request + 0x6A,
// verified: cluster 0x714 -> 0x77E Caddy 20.11., gateway 0x710 -> 0x77A Passat) and the OBD engine/gearbox range
// 0x7E0-0x7E7 (answer + 8). Asked 22 F187 (VW spare part number). Each ECU that answers (or refuses = NRC) gets a
// status line "PROBE VW <tx> <part no.>" / "PROBE VW <tx> nrc=<code>" - the car is on the modem, the web is out of
// reach (Caddy). 136 addresses, 1 s each without an answer (nbread.h TMO) = about 2.5 min with the ignition on.
#define VW_N 136
static bool s_probeVw;
static int probeCount() { return s_probeVw ? VW_N : (int)K0_ADDR_N; }
static void probeAddr(int i, uint32_t* tx, uint32_t* rx)
{
  if (!s_probeVw) { *tx = K0_ADDR[i][0]; *rx = K0_ADDR[i][1]; return; }
  if (i < 128) { *tx = 0x700 + i; *rx = *tx + 0x6A; }
  else { *tx = 0x7E0 + (i - 128); *rx = *tx + 8; }
}
static volatile int s_probeBus, s_probeIdx = -1;
static char s_probeOut[1400];
static int s_probeLen, s_probeFound;
void probeStart(int bus, bool vw)
{
  s_probeLen = 0; s_probeOut[0] = 0; s_probeFound = 0; s_probeBus = bus; s_probeVw = vw; s_probeIdx = 0;
}
void probeStart(int bus) { probeStart(bus, false); }
int probeStatus(char* buf, int cap)
{
  return snprintf(buf, cap, "%s %s %d/%d found=%d: %s", s_probeVw ? "VW" : "K0", s_probeIdx < 0 ? "done" : "running",
                  s_probeIdx < 0 ? probeCount() : s_probeIdx, probeCount(), s_probeFound, s_probeOut);
}
static bool probeTick()
{
  if (s_probeIdx < 0) return false;
  if (s_probeIdx >= probeCount()) {
    s_probeIdx = -1;
    char m[56];
    snprintf(m, sizeof(m), "PROBE %s done bus=%d found=%d", s_probeVw ? "VW" : "K0", s_probeBus, s_probeFound);
    statusLine(m);
    s_log.logEvent(s_probeOut);
    return true;
  }
  NbRead r = {};
  r.bus = s_probeBus;
  probeAddr(s_probeIdx, &r.txId, &r.rxId);
  if (s_probeVw) { r.req[0] = 0x22; r.req[1] = 0xF1; r.req[2] = 0x87; }
  else { r.req[0] = 0x22; r.req[1] = 0xF0; r.req[2] = 0xFE; }
  r.reqLen = 3;
  static uint8_t resp[NB_READ_MAX];
  int len = 0; uint8_t nrc = 0;
  int res = busExchange(&r, resp, sizeof(resp), &len, &nrc);
  if (!s_probeVw && res != NBR_OK && res != NBR_NRC) { r.req[2] = 0x80; res = busExchange(&r, resp, sizeof(resp), &len, &nrc); }
  if (s_probeVw && (res == NBR_OK || res == NBR_NRC)) {   // CD1: one status line per ECU found
    char pn[20] = "";
    int k = 0;
    for (int j = 3; res == NBR_OK && j < len && k < (int)sizeof(pn) - 1; j++)
      if (resp[j] >= 0x20 && resp[j] < 0x7F) pn[k++] = (char)resp[j];
    pn[k] = 0;
    char m[56];
    if (res == NBR_OK) snprintf(m, sizeof(m), "PROBE VW %X %s", (unsigned)r.txId, pn[0] ? pn : "-");
    else snprintf(m, sizeof(m), "PROBE VW %X nrc=%02X", (unsigned)r.txId, (unsigned)nrc);
    statusLine(m);
  }
  if ((res == NBR_OK || res == NBR_NRC) && s_probeLen < (int)sizeof(s_probeOut) - 16) {
    s_probeFound++;
    s_probeLen += snprintf(s_probeOut + s_probeLen, sizeof(s_probeOut) - s_probeLen, "%X%s ",
                           (unsigned)r.txId, res == NBR_OK ? "" : "n");   // "n" = answered with a refusal
  }
  s_probeIdx++;
  return true;
}

// ---- CD13 / FleetNest FN308 (1.12.2026, Vojtech "1 ano"): probe by VIN - the question list comes from FleetNest.
// Why: a customer puts a new box (channel v2o_probe) into a car and starts the engine; FleetNest picks the questions
// for that car from its VIN (make / platform) and gives it a profile from the answers - no person in the loop.
// Flow: vinTick reads the VIN 5 s after an engine start and sends it -> probePlVinRead() asks otaTask for the list
// AT ONCE (probe.txt over the OTA server from FleetNest GET .../probe/); an empty list (FleetNest not ready yet) is
// asked again every 60 s while the engine runs, at most 10 times (Vojtech 1.12.: "2 hodiny caka z nastartovanym
// motorom?" - the 2 h WiFi-list clock stays only as a fallback for a changed list). A list whose version is already
// done (NVS PRB_DONE) does nothing. The questions run one by one with the engine on (read services only, nbread.h);
// engine off midway = the run is dropped and starts from the first question at the next engine start (no half
// result). Result: one line per question "<bus> <tx> <rx> <request> ok|nrc=<hex>|none|err=<result> <ms> <answer
// hex>" + "PROBE done v=<version> found=<n>" (found = ok lines), POSTed by otaTask (probe?v=) until the server says
// 200, then PRB_DONE = version. The result is in PSRAM only: lost in deep sleep / power loss -> the probe runs again.
#define PL_MAX      512                       // questions kept (the VW list is 136)
#define PL_LINE     300                       // one result line at most (128 answer bytes = 256 hex)
#define PL_RETRY_MS 60000UL
#define PL_TRIES    10
static NbRead* s_pl;                          // the list (PSRAM)
static int s_plN;
static char s_plVer[24], s_plDone[24];
static volatile int s_plIdx = -1;             // the question running, -1 = none
static char* s_plOut;                         // the result text (PSRAM)
static int s_plOutLen, s_plFound;
static volatile bool s_plReady;               // a finished result waits for the upload
static volatile uint32_t s_plNextAt;          // otaTask: fetch the list at this millis(), 0 = not wanted
static uint8_t s_plTries;
static bool s_plLoaded;

static void plLoadDone()
{
  if (s_plLoaded) return;
  s_plLoaded = true;
  size_t l = sizeof(s_plDone);
  if (nvs_get_str(nvs, "PRB_DONE", s_plDone, &l) != ESP_OK) s_plDone[0] = 0;
}

void probePlVinRead() { s_plTries = 0; s_plNextAt = millis() | 1; }   // vinTick: the VIN was read
bool probePlDue() { return s_plNextAt && s_engineOn && (int32_t)(millis() - s_plNextAt) >= 0; }

// otaTask: the answer of probe.txt (code = HTTP code; clock = the 2 h fallback, no retries)
void probePlStore(int code, const String& body, bool clock)
{
  plLoadDone();
  // a run or an unsent result keeps its list: the loop task reads s_pl while this (otaTask) would overwrite it
  if (s_plIdx >= 0 || s_plReady) { if (!clock) s_plNextAt = 0; return; }
  char ver[24] = "";
  int n = 0, bad = 0;
  if (code == 200) {
    if (!s_pl) s_pl = (NbRead*)ps_calloc(PL_MAX, sizeof(NbRead));
    int from = 0;
    while (s_pl && from < (int)body.length()) {
      int to = body.indexOf('\n', from);
      if (to < 0) to = body.length();
      String ln = body.substring(from, to);
      from = to + 1;
      ln.trim();
      if (ln.startsWith("V\t")) { snprintf(ver, sizeof(ver), "%s", ln.c_str() + 2); continue; }
      if (!ln.startsWith("Q\t")) continue;
      ln = ln.substring(2);
      ln.replace('\t', ',');                  // "<bus>,<tx>,<rx>,<request>" = the READ= syntax
      NbRead r;
      if (n < PL_MAX && nbReadParse(ln.c_str(), &r) && nbReadAllowed(r.req, r.reqLen) && r.bus >= 1 && r.bus <= 3) s_pl[n++] = r;
      else bad++;
    }
  }
  if (!ver[0] || !n) {                        // nothing to ask (yet)
    if (!clock && s_plNextAt) {
      if (++s_plTries < PL_TRIES) s_plNextAt = (millis() + PL_RETRY_MS) | 1;
      else { s_plNextAt = 0; statusLine(code == 200 ? "PROBE list empty after 10 tries" : "PROBE list ERR after 10 tries"); }
    }
    return;
  }
  s_plNextAt = 0;
  if (!strcmp(ver, s_plDone) || (!strcmp(ver, s_plVer) && (s_plIdx >= 0 || s_plReady))) return;   // done / running
  s_plIdx = -1;
  s_plReady = false;
  s_plN = n;
  snprintf(s_plVer, sizeof(s_plVer), "%s", ver);
  char m[56];
  snprintf(m, sizeof(m), "PROBE list v=%.16s n=%d bad=%d", s_plVer, n, bad);
  statusLine(m);
}

// otaTask: the result to upload; probePlSent() after the server's 200
bool probePlResult(const char** text, int* len, const char** ver)
{
  if (!s_plReady) return false;
  *text = s_plOut; *len = s_plOutLen; *ver = s_plVer;
  return true;
}
void probePlSent()
{
  s_plReady = false;
  snprintf(s_plDone, sizeof(s_plDone), "%s", s_plVer);
  nvs_set_str(nvs, "PRB_DONE", s_plDone);
  nvs_commit(nvs);
  char m[56];
  snprintf(m, sizeof(m), "PROBE sent v=%.16s", s_plVer);
  statusLine(m);
}

static bool plTick()
{
  plLoadDone();
  if (s_plIdx < 0) {
    if (!s_plN || s_plReady || !s_engineOn || !strcmp(s_plVer, s_plDone)) return false;
    if (!s_plOut) s_plOut = (char*)ps_malloc(PL_MAX * PL_LINE + 64);
    if (!s_plOut) return false;
    s_plOutLen = 0; s_plOut[0] = 0; s_plFound = 0; s_plIdx = 0;
    char m[56];
    snprintf(m, sizeof(m), "PROBE start v=%.16s n=%d", s_plVer, s_plN);
    statusLine(m);
    return true;
  }
  if (!s_engineOn) {                          // no half result: again from the first question at the next start
    char m[56];
    snprintf(m, sizeof(m), "PROBE stopped engine off %d/%d", s_plIdx, s_plN);
    statusLine(m);
    s_plIdx = -1;
    return false;
  }
  if (s_plIdx >= s_plN) {
    s_plOutLen += snprintf(s_plOut + s_plOutLen, 64, "PROBE done v=%s found=%d\n", s_plVer, s_plFound);
    char m[56];
    snprintf(m, sizeof(m), "PROBE done v=%.16s found=%d", s_plVer, s_plFound);
    statusLine(m);
    s_plIdx = -1;
    s_plReady = true;
    return true;
  }
  NbRead r = s_pl[s_plIdx];
  static uint8_t resp[NB_READ_MAX];
  int len = 0; uint8_t nrc = 0;
  uint32_t t0 = millis();
  int res = busExchange(&r, resp, sizeof(resp), &len, &nrc);
  uint32_t ms = millis() - t0;
  char* o = s_plOut + s_plOutLen;
  int n = snprintf(o, PL_LINE, "%u %X %X ", (unsigned)r.bus, (unsigned)r.txId, (unsigned)r.rxId);
  for (int i = 0; i < r.reqLen; i++) n += snprintf(o + n, PL_LINE - n, "%02X", r.req[i]);
  if (res == NBR_OK) { n += snprintf(o + n, PL_LINE - n, " ok"); s_plFound++; }
  else if (res == NBR_NRC) n += snprintf(o + n, PL_LINE - n, " nrc=%02X", (unsigned)nrc);
  else if (res == NBR_NO_REPLY) n += snprintf(o + n, PL_LINE - n, " none");
  else n += snprintf(o + n, PL_LINE - n, " err=%d", res);   // e.g. 5 = only the first frame came (FN310-3)
  n += snprintf(o + n, PL_LINE - n, " %lu ", (unsigned long)ms);
  for (int i = 0; i < len && n < PL_LINE - 4; i++) n += snprintf(o + n, PL_LINE - n, "%02X", resp[i]);
  n += snprintf(o + n, PL_LINE - n, "\n");
  s_plOutLen += n;
  s_plIdx++;
  return true;
}

// ---- p86 (28.10.2026): DID scan of one ECU - 22 <DID> for every DID of a range; every positive
// answer as an SD event line "SCAN <tx> <DID> <answer hex>" (download: /api/events/0), counts at the end
// as a FleetNest line. Web: SCAN=<bus>,<tx hex>,<rx hex>,<from hex>,<to hex>; SCAN? ; SCAN=0 stops.
// Only reading (service 22). To find what an ECU knows that the Diagbox DB does not list (speed sign).
// Loop mode (user 28.10: "nebude bežať stále?"): SCAN_AUTO=<same args> is kept in NVS; at every engine
// START the scan starts and repeats until the engine stops - the first pass logs every answer, later
// passes only the DIDs whose answer changed (a CRC per DID in PSRAM), so a sign change shows with its time.
static volatile int32_t s_scanCur = -1;
static uint32_t s_scanFrom, s_scanTo, s_scanTx, s_scanRx, s_scanOk, s_scanNrc, s_scanNone, s_scanPass;
static uint8_t s_scanBus;
static bool s_scanLoop;
static uint32_t* s_scanCrc;                   // one CRC per DID of the range (0 = no answer yet)
static char s_scanAuto[40];
static uint32_t crcOf(const uint8_t* d, int n) { uint32_t c = 2166136261u; for (int i = 0; i < n; i++) c = (c ^ d[i]) * 16777619u; return c | 1; }
static bool scanParse(const char* a, unsigned* bus, unsigned* tx, unsigned* rx, unsigned* from, unsigned* to)
{
  return sscanf(a, "%u,%x,%x,%x,%x", bus, tx, rx, from, to) == 5 && *bus >= 1 && *bus <= 3 && *from <= *to && *to <= 0xFFFF;
}
static bool scanBegin(const char* a, bool loop)
{
  unsigned bus, tx, rx, from, to;
  if (!scanParse(a, &bus, &tx, &rx, &from, &to)) return false;
  s_scanBus = bus; s_scanTx = tx; s_scanRx = rx; s_scanFrom = from; s_scanTo = to; s_scanLoop = loop;
  s_scanOk = s_scanNrc = s_scanNone = 0; s_scanPass = 1;
  if (s_scanCrc) { free(s_scanCrc); s_scanCrc = nullptr; }
  s_scanCrc = (uint32_t*)ps_calloc(to - from + 1, sizeof(uint32_t));
  char m[80];
  snprintf(m, sizeof(m), "SCAN start bus=%u %X->%X %04X-%04X%s", bus, tx, rx, from, to, loop ? " loop" : "");
  s_log.logEvent(m);
  s_scanCur = from;
  return true;
}
bool scanStart(const char* a) { return scanBegin(a, false); }
bool scanSetAuto(const char* a)                // "" = off
{
  unsigned b, t, r, f, e;
  if (a[0] && !scanParse(a, &b, &t, &r, &f, &e)) return false;
  snprintf(s_scanAuto, sizeof(s_scanAuto), "%s", a);
  nvs_set_str(nvs, "SCAN_AUTO", s_scanAuto); nvs_commit(nvs);
  return true;
}
static void scanAutoTick()                     // from autoReadTick's START/STOP view
{
  static bool was;
  static bool loaded;
  if (!loaded) { size_t l = sizeof(s_scanAuto); nvs_get_str(nvs, "SCAN_AUTO", s_scanAuto, &l); loaded = true; }
  bool on = s_engineOn;
  if (on && !was && s_scanAuto[0]) scanBegin(s_scanAuto, true);
  if (!on && was && s_scanLoop) { s_scanCur = -1; s_log.logEvent("SCAN loop stop (engine off)"); }
  was = on;
}
void scanStop() { s_scanCur = -1; }
int scanStatus(char* buf, int cap)
{
  return snprintf(buf, cap, "%s%s pass=%u auto='%s' %X cur=%04X to=%04X ok=%u nrc=%u none=%u", s_scanCur < 0 ? "idle" : "running",
                  s_scanLoop ? " loop" : "", (unsigned)s_scanPass, s_scanAuto,
                  (unsigned)s_scanTx, (unsigned)(s_scanCur < 0 ? 0 : s_scanCur), (unsigned)s_scanTo,
                  (unsigned)s_scanOk, (unsigned)s_scanNrc, (unsigned)s_scanNone);
}
static bool scanTick()
{
  if (s_scanCur < 0) return false;
  static uint32_t lastReq;                   // at most 20 requests/s: the BSI forwards each one to the
  if (millis() - lastReq < 50) return true;  // slower body bus of the ECU (user 28.10: bus load)
  lastReq = millis();
  if ((uint32_t)s_scanCur > s_scanTo && s_scanLoop) {        // next pass
    char m[64];
    snprintf(m, sizeof(m), "SCAN pass %u done ok=%u nrc=%u none=%u", (unsigned)s_scanPass,
             (unsigned)s_scanOk, (unsigned)s_scanNrc, (unsigned)s_scanNone);
    s_log.logEvent(m);
    if (s_scanPass == 1) statusLine(m);
    s_scanPass++; s_scanOk = s_scanNrc = s_scanNone = 0;
    s_scanCur = s_scanFrom;
    return true;
  }
  if ((uint32_t)s_scanCur > s_scanTo) {
    s_scanCur = -1;
    char m[56];
    snprintf(m, sizeof(m), "SCAN done %X ok=%u nrc=%u none=%u", (unsigned)s_scanTx,
             (unsigned)s_scanOk, (unsigned)s_scanNrc, (unsigned)s_scanNone);
    statusLine(m);
    s_log.logEvent(m);
    return true;
  }
  NbRead r = {};
  r.bus = s_scanBus; r.txId = s_scanTx; r.rxId = s_scanRx;
  r.req[0] = 0x22; r.req[1] = (uint8_t)(s_scanCur >> 8); r.req[2] = (uint8_t)s_scanCur; r.reqLen = 3;
  static uint8_t resp[NB_READ_MAX];
  int len = 0; uint8_t nrc = 0;
  int res = busExchange(&r, resp, sizeof(resp), &len, &nrc);
  if (res == NBR_OK) {
    s_scanOk++;
    uint32_t* slot = s_scanCrc ? &s_scanCrc[s_scanCur - s_scanFrom] : nullptr;
    uint32_t c = crcOf(resp, len);
    if (slot && *slot == c) { s_scanCur++; return true; }  // unchanged since the last pass: not logged
    if (slot) *slot = c;
    char line[300];
    int n = snprintf(line, sizeof(line), "SCAN %X %04X ", (unsigned)s_scanTx, (unsigned)s_scanCur);
    for (int i = 0; i < len && n < (int)sizeof(line) - 3; i++) n += snprintf(line + n, sizeof(line) - n, "%02X", resp[i]);
    s_log.logEvent(line);
  } else if (res == NBR_NRC) s_scanNrc++;
  else s_scanNone++;
  s_scanCur++;
  return true;
}
#endif  // NB_PROBE

// PG233 (18.11.2026, Vojtech; FleetNest FN245 takes VIN= from the login event and offers the car with that VIN):
// the car's VIN, OBD service 09 PID 02 (SAE J1979) to the engine 0x7E0/0x7E8, once per engine start (5 s after it,
// the bus is awake), CAN1 (OBD 6/14) first, then CAN2 (OBD 3/8). Kept in NVS "VIN": a box moved to another car
// sends the new one at the next login, a new value goes to FleetNest at once as the status line "VIN <17>".
// UDS 22 F190 is not tried (Vojtech 18.11.: it answered in one car only - Toyota radio 17.11.). Which cars answer
// 09 02 and on which bus: NEOVERENE.
const char* telemetryVin() { return s_vin; }
static bool vinChar(uint8_t c) { return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z' && c != 'I' && c != 'O' && c != 'Q'); }
static bool vinTick()
{
  static bool wasOn, want;
  static uint32_t onAt;
  bool on = s_engineOn;
  if (on && !wasOn) { want = true; onAt = millis(); }
  wasOn = on;
  if (!want || !on || millis() - onAt < 5000) return false;
  want = false;
  NbRead r = {};
  r.txId = 0x7E0; r.rxId = 0x7E8;
  r.req[0] = 0x09; r.req[1] = 0x02; r.reqLen = 2;
  static uint8_t resp[NB_READ_MAX];
  int len = 0, res = NBR_NO_REPLY;
  uint8_t nrc = 0;
  for (uint8_t bus = 1; bus <= 2; bus++) {
    r.bus = bus;
    lastStep("vin bus %u", bus);
    res = busExchange(&r, resp, sizeof(resp), &len, &nrc);
    if (res == NBR_OK || res == NBR_NRC) break;
  }
  char line[300];
  nbReadLine(line, sizeof(line), 999, &r, res, nrc, resp, len);
  s_log.logEvent(line);
  nbout.println(line);
  bool ok = res == NBR_OK && len >= 19 && resp[0] == 0x49 && resp[1] == 0x02;
  for (int i = 0; ok && i < 17; i++) ok = vinChar(resp[len - 17 + i]);   // the VIN = the last 17 bytes
  if (!ok) return true;
#if NB_PROBE
  probePlVinRead();                           // CD13: the question list for this car now
#endif
  char v[18];
  memcpy(v, resp + len - 17, 17);
  v[17] = 0;
  if (strcmp(v, s_vin)) {
    strcpy(s_vin, v);
    nvs_set_str(nvs, "VIN", s_vin);
    nvs_commit(nvs);
    char m[32];
    snprintf(m, sizeof(m), "VIN %s", s_vin);
    statusLine(m);
  }
  return true;
}

// PG277 (18.11.2026, Vojtech "277 dočasne, kým nebudú dokončené profily vo FleetNest, do 2Z; potom to musí byť
// všeobecné na každom FW"): a car WITHOUT a profile (VEH= empty - VW Caddy 2Z) is asked over standard OBD-II.
// Why: the engine was known only from the K0 frame 0x208 (cardecode.cpp), a3 had no OBD questions at all - without
// a profile no ENGINE START / STOP, so no VIN read (vinTick) and no trips by engine.
//  - the car off: nothing is sent on CAN (no bus wake, no battery load). Asked only while the 12 V shows charging
//    (>= ENGINE_OFF_VOLTAGE 12.8 V, the v1F engine-on level, standby.h) or rose by >= 0.5 V within 10 s (a start).
//    The agreed design said 13.0 V; 12.8 V is the level the rest of the firmware already uses for "engine on".
//  - every 2 s one question to 7DF (functional), answer 7E8: 01 0C rpm; with the engine on every 2nd is 01 0D speed.
//    rpm > 0 -> carFromObd -> engineTick: ENGINE START as with K0; no rpm > 0 for ENGINE_SILENT_MS -> ENGINE STOP.
//  - bus 1, then 2; the bus that answered is kept. 3 questions in a row without an answer -> 60 s pause (a car that
//    does not answer is not asked every 2 s while the alternator charges), status line "OBD no answer <v> V" once.
//  - status line "OBD rpm bus <n> <v> V" at the first answer of each start: the voltage shows whether 12.8 V fits this
//    car (VW Euro 5 may have a smart alternator - NEOVERENÉ).
#define OBD_EVERY_MS   2000UL
#define OBD_PAUSE_MS   60000UL
static bool obdTick()
{
  static float vHist[10];
  static uint8_t vN, vPos;
  static uint32_t vAt, lastAsk, pauseUntil;
  static uint8_t bus, misses, toggle;
  static bool told, toldMiss;
  // PG283: a server profile says itself whether the engine comes from OBD ("M obd"); without one, as PG277:
  // only with VEH= empty (K0 reads its own way)
  const Profile* pf = profileGet();
  if (pf ? !pf->motorObd : carProfile()[0] != 0) return false;
  uint32_t ms = millis();
  float v = read12V();
  if (ms - vAt >= 1000) { vAt = ms; vHist[vPos] = v; vPos = (vPos + 1) % 10; if (vN < 10) vN++; }
  float vMin = v;
  for (uint8_t i = 0; i < vN; i++) if (vHist[i] < vMin) vMin = vHist[i];
  bool armed = s_engineOn || v >= ENGINE_OFF_VOLTAGE || v - vMin >= 0.5f;
  if (!armed) { told = false; toldMiss = false; misses = 0; return false; }
  if (ms - lastAsk < OBD_EVERY_MS || (pauseUntil && (int32_t)(pauseUntil - ms) > 0)) return false;
  lastAsk = ms;
  pauseUntil = 0;
  bool speed = s_engineOn && (++toggle & 1);
  NbRead r = {};
  r.txId = 0x7DF; r.rxId = 0x7E8;
  r.req[0] = 0x01; r.req[1] = speed ? 0x0D : 0x0C; r.reqLen = 2;
  // PG283: in the speed slot a due OBD item of the profile is asked instead (each every its own seconds)
  static uint32_t itemAt[PROF_OBD_MAX];
  int item = -1;
  if (speed && pf)
    for (uint8_t i = 0; i < pf->nObd && item < 0; i++)
      if (!itemAt[i] || ms - itemAt[i] >= pf->obd[i].everyS * 1000UL) item = i;
  if (item >= 0) {
    itemAt[item] = ms;
    r.txId = pf->obd[item].tx ? pf->obd[item].tx : 0x7DF;
    r.rxId = pf->obd[item].rx ? pf->obd[item].rx : 0x7E8;
    r.req[1] = pf->obd[item].obdPid;
  }
  static uint8_t resp[NB_READ_MAX];
  int len = 0, res = NBR_NO_REPLY;
  uint8_t nrc = 0;
  for (uint8_t b = bus ? bus : 1; b <= 2; b++) {
    r.bus = b;
    lastStep("obd bus %u", b);
    res = busExchange(&r, resp, sizeof(resp), &len, &nrc);
    if (res == NBR_OK) { bus = b; break; }
    if (bus) break;                                  // the known bus did not answer: no hunting every 2 s
  }
  if (res != NBR_OK || len < 3 || resp[0] != 0x41 || resp[1] != r.req[1]) {
    if (++misses >= 3) {
      misses = 0;
      pauseUntil = ms + OBD_PAUSE_MS;
      if (!toldMiss) {
        toldMiss = true;
        char m[40];
        snprintf(m, sizeof(m), "OBD no answer %.1f V", v);
        statusLine(m);
      }
    }
    return true;
  }
  misses = 0;
  if (item >= 0) {                                      // PG283: the raw data bytes (max 4), FleetNest decodes them
    uint32_t v = 0;
    for (int k = 2; k < len && k < 6; k++) v = (v << 8) | resp[k];
    s_obdVal[item] = v; s_obdAt[item] = ms;
    return true;
  }
  if (speed) { carFromObd(-1, resp[2]); return true; }
  if (len < 4) return true;
  float rpm = (resp[2] * 256 + resp[3]) / 4.0f;
  carFromObd(rpm, -1);
  if (rpm > 0 && !told) {
    told = true;
    char m[40];
    snprintf(m, sizeof(m), "OBD rpm bus %u %.1f V", (unsigned)bus, v);
    statusLine(m);
  }
  return true;
}

const char* telemetryLinkName() { return s_client.link ? s_client.link->name() : "-"; }   // PG233 (install.cpp)
const char* telemetryCellState() { return s_cell.status(); }                            // PG233 mini page
int telemetryCsq() { return s_csq && millis() - s_csqAt < CSQ_FRESH_MS ? s_csq : 0; }

// PG319 (profile.h "F"): the profile's fast UDS reads, each every its own seconds while the engine runs; the answer
// bytes after "62 <did>" are kept and go into the next record once when they differ from the last answer.
// PG322 (Vojtech 24.11.2026 "322 áno"): an item is never switched off, only slowed down. FAST_MISS_MAX misses in a
// row (no reply or NRC 0x31 "not supported") -> asked every FAST_SLOW_MS ("PROFIL F<n> 60s ..."); the first answer
// again -> back to its own seconds ("PROFIL F<n> 1s"). Why: a silent unit asked every second only loads the bus
// (Peugeot: CVM D409 187x no reply, PG-p13), but switching off for the drive would lose a camera that only starts late.
// Misses in the first FAST_GRACE_MS after the engine START are not counted - the camera may still be booting (how long
// it needs: NEOVERENÉ).
#define FAST_MISS_MAX 10
#define FAST_SLOW_MS  60000UL
#define FAST_GRACE_MS 60000UL
static bool fastReadTick()
{
  const Profile* pf = profileGet();
  static bool wasOn;
  static uint32_t onAt;
  if (s_engineOn && !wasOn) onAt = millis();
  wasOn = s_engineOn;
  if (!pf || !pf->nFast || !s_engineOn) return false;
  static uint32_t at[PROF_FAST_MAX];
  static uint8_t miss[PROF_FAST_MAX], bus[PROF_FAST_MAX];
  static bool slow[PROF_FAST_MAX];
  uint32_t ms = millis();
  int item = -1;
  for (uint8_t i = 0; i < pf->nFast && item < 0; i++)
    if (!at[i] || ms - at[i] >= (slow[i] ? FAST_SLOW_MS : pf->fast[i].everyS * 1000UL)) item = i;
  if (item < 0) return false;
  at[item] = ms;
  const ProfFast& q = pf->fast[item];
  NbRead r = {};
  r.txId = q.tx; r.rxId = q.rx;
  r.req[0] = 0x22; r.req[1] = q.did >> 8; r.req[2] = q.did & 0xFF; r.reqLen = 3;
  static uint8_t resp[NB_READ_MAX];
  int len = 0, res = NBR_NO_REPLY;
  uint8_t nrc = 0;
  for (int k = 0; k < 2; k++) {
    uint8_t b = bus[item] ? (k ? 0 : bus[item]) : q.buses[k];
    if (!b) break;
    r.bus = b;
    lastStep("fast read %u bus %u", (unsigned)item, b);
    res = busExchange(&r, resp, sizeof(resp), &len, &nrc);
    if (res == NBR_OK || res == NBR_NRC) { bus[item] = b; break; }
  }
  if (res != NBR_OK || len < 3 || resp[0] != 0x62 || resp[1] != r.req[1] || resp[2] != r.req[2]) {
    bool counts = res == NBR_NO_REPLY || (res == NBR_NRC && nrc == 0x31);
    if (counts && ms - onAt >= FAST_GRACE_MS && !slow[item] && ++miss[item] >= FAST_MISS_MAX) {
      slow[item] = true;
      char m[48];
      snprintf(m, sizeof(m), "PROFIL F%u 60s %s", (unsigned)item, res == NBR_NRC ? "NRC 31" : "no reply");
      statusLine(m);
    }
    return true;
  }
  miss[item] = 0;
  if (slow[item]) {
    slow[item] = false;
    char m[32];
    snprintf(m, sizeof(m), "PROFIL F%u %us", (unsigned)item, (unsigned)q.everyS);
    statusLine(m);
  }
  uint8_t n = len - 3 > 8 ? 8 : len - 3;
  portENTER_CRITICAL(&s_fastMux);
  FastVal& f = s_fast[item];
  if (n != f.n || memcmp(f.raw, resp + 3, n)) { memcpy(f.raw, resp + 3, n); f.n = n; f.chg++; }
  portEXIT_CRITICAL(&s_fastMux);
  return true;
}

void readTick()
{
#if NB_PROBE
  scanAutoTick();                           // p86 loop: start at engine START, stop at STOP
  if (vinTick()) return;                    // PG233 first: CD13 needs the VIN for its list
  if (plTick()) return;                     // CD13: probe by VIN, one question per call
  if (probeTick()) return;                  // p84: the probe owns the bus while it runs
  if (scanTick()) return;                   // p86
#endif
  if (vinTick()) return;                    // PG233
  NbRead r;
  uint32_t seq;
  if (!nbReadTake(&r, &seq)) {                // PG277: OBD only without a profile; PG319: fast reads before the round
    if (!obdTick() && !fastReadTick()) autoReadTick();
    return;
  }
  static uint8_t resp[NB_READ_MAX];
  int len = 0;
  uint8_t nrc = 0;
  int res = busExchange(&r, resp, sizeof(resp), &len, &nrc);
  nbReadSetResult(seq, res, nrc, resp, len);
  char line[300];
  nbReadLine(line, sizeof(line), seq, &r, res, nrc, resp, len);
  nbout.println(line);
  s_log.logEvent(line);
}

// /api/live (web page): what the box sees now
int telemetryLive(char* buf, int size)
{
  CarValues cv = carValues();
  GnssFix fx = fixGet();
  uint32_t ms = millis();
  auto age = [&](uint32_t at) -> long { return at ? (long)(ms - at) : -1L; };
  return snprintf(buf, size,
      "{\"v\":%.2f,\"engine\":%d,\"veh\":\"%s\",\"rpm\":%.0f,\"rpm_age\":%ld,\"eng_state\":%u,\"odo\":%lu,\"odo_age\":%ld,"
      "\"fuel\":%.1f,\"fuel_age\":%ld,\"urea_km\":%lu,\"urea_age\":%ld,"
      "\"gps\":{\"fix\":%d,\"lat\":%.6f,\"lng\":%.6f,\"kph\":%.1f,\"sats\":%u,\"age\":%ld},"
      "\"net\":{\"link\":\"%s\",\"login\":%d,\"cell\":\"%s\",\"tx\":%lu,\"bytes\":%lu},"
      "\"can1\":{\"frames\":%lu,\"kbit\":%lu,\"found\":%d,\"last_age\":%ld},\"file\":%lu,\"pending\":%lu}",
      read12V(), s_engineOn ? 1 : 0, carProfile(), cv.rpm, age(cv.rpmAt), cv.engState, (unsigned long)cv.odoKm, age(cv.odoAt),
      cv.fuelL, age(cv.fuelAt), (unsigned long)cv.ureaKm, age(cv.ureaAt),
      fx.valid ? 1 : 0, fx.lat, fx.lng, fx.kph, (unsigned)fx.sats, age(fx.at),
      s_client.link ? s_client.link->name() : "-", s_client.login ? 1 : 0, s_cell.status(),
      (unsigned long)s_client.txCount, (unsigned long)s_client.txBytes,
      (unsigned long)can1Stats().frames, (unsigned long)can1Stats().kbit, can1Stats().speedFound ? 1 : 0,
      age(can1Stats().lastFrameMs), (unsigned long)s_log.id(), (unsigned long)txqPending());
}

int telemetryModemAt(const char* cmd, char* out, int cap) { return s_cell.raw(cmd, 5000, out, cap); }
