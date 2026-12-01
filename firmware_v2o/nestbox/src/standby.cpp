// Standby of NestBox_v2O - see standby.h.
#include "dbglog.h"                  // CD7: detail lines only with DEBUG=1
#include "otaverify.h"
#include "standby.h"
#include "netlog.h"                  // PG101: nbout = Serial + /api/serial
#include <WiFi.h>
#include <esp_sleep.h>
#include <esp32/ulp.h>
#include <ulp_adc.h>
#include "esp32-hal-periman.h"
#include <soc/rtc.h>
#include <soc/sens_reg.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include "canbus1.h"
#include "txqueue.h"
#ifdef TEST_SLEEP_BACKLOG
extern volatile bool g_txqTestHold;   // txqueue.cpp
#endif
#include "ota.h"
#include "laststep.h"

float read12V();                      // telemetry.cpp
void telemetryGpsStartNext(char mode);
bool telemetryEngineOn();
void telemetryRecordNow();
bool telemetryRecordDone();
bool telemetryPollFix();
void telemetryCellOff();
void logNetEvent(const char* text);
void prepareRestart(const char* why);  // main.cpp

float adc12vFactor();                       // PG285: telemetry.cpp, the calibrated factor of this box (default 195.7)
#define ADC_12V_FACTOR_SB adc12vFactor()    // raw / factor = volts
#define FALSE_WAKES_RAISE 3           // after this many unconfirmed ULP wakes in a row: threshold up
#define FALSE_WAKE_RAISE_V 0.3f
// PG50 (2026-11-08, NAVRH 9 rule "the ULP runs only during the sleep"). Why: Peugeot 6.11 (boot 178 -> 179) and
// 7.11 (boot 184 -> 185, 34 km driven, not recorded) the sleep had "ULP n=0" - the ULP program never ran, an
// engine start could not wake the box. Both sleeps came after a REPORT (timer) wake; after a timer wake the ULP
// kept running while the chip was awake, analogRead() took ADC1 from it meanwhile (ESP-IDF 4.4 adc1_get_raw sets
// the RTC controller and resets its FSM, adc_common.c:405-415) and ulpStart() then loaded the new program over
// it - ulp_run() on the ESP32 only restarts the timer, it does not reset a stuck ULP (ulp.c:45-63). Not proven
// (NEOVERENE which of the two stops it); the data fit (after VOLTAGE wakes the ULP had ended with I_END itself).
#define ULP_CHECK_MS    600           // > 2 ULP periods: the run counter must move before the sleep
#define ULP_TRIES       3
#define ULP_FALLBACK_S  600           // no ULP: wake every 10 min and measure 12 V (emergency only)
// PG-p23 / PG60 (2026-11-09, FleetNest FN73, Vojtech). Why: Peugeot 9.11. boot 203 woke "wake=VOLTAGE" at 06:37:52
// with the engine already running - the driver door opened before the start was never seen (the 12 V rises only
// with the engine). CAN1 RX (GPIO 26 = an RTC pin) wakes the chip with ext1 at the first dominant bit (the
// transceiver output is low): SN65HVD233 datasheet SLLS557H 10.3.4 - with RS high (listen only, as the box keeps it)
// the receiver stays active, 200 uA typ., "monitor the R output pin for a falling edge". ext1, not ext0: ext0 cannot
// run together with the ULP wake on the ESP32 (esp_sleep.h). Peugeot data (FleetNest DB, box awake): 26.-27.10. and
// 28.-29.10. 0 CAN1 frames for ~18 h each night (no wakes of the bus by itself seen); 27.10. the first frames
// 11:17:03 at 11.2 V, engine 14.3 V 11:17:14. NEOVERENE until the bench test: the transceiver part on the board,
// RS high + its supply kept in deep sleep, ext1 catching a 2-10 us dominant bit, the sleep current.
// False wakes (bus waking without the engine): more than CAN_WAKE_MAX in CAN_WAKE_WIN_S -> CAN wake off until the
// engine runs or the 3 h report wake (the BOOT line says "wake=CAN n=<n> off") - precaution, none seen yet.
#define CAN_WAKE_GPIO   26            // = HW_CAN1_RX
#define CAN_WAKE_MAX    6
#define CAN_WAKE_WIN_S  3600

// RTC slow memory, start reserved for the ULP (CONFIG_ULP_COPROC_RESERVE_MEM 512 B = 128 words)
// p62 (27.10.2026): counters of one sleep, read at the wake - where does the ULP wake fail?
enum { ULP_THR = 0, ULP_LAST = 1, ULP_RUNS = 2, ULP_MIN = 3, ULP_MAX = 4, ULP_OVER = 5, ULP_NRDY = 6,
       ULP_WAKES = 7, ULP_PROG = 10 };

RTC_DATA_ATTR static time_t s_nextReport;     // time() of the next parked report (time() runs on in deep sleep)
RTC_DATA_ATTR static uint8_t s_falseWakes;    // ULP wakes not confirmed by the 5 s reading, in a row
RTC_DATA_ATTR static uint16_t s_thrRaise;     // raw x4 added to the ULP threshold after false wakes
RTC_DATA_ATTR static uint8_t s_ulpTest;       // SLEEP_ULP test: a wake always boots (no sleep again)
RTC_DATA_ATTR static uint8_t s_ulpArmed;      // p62: the ULP watched this sleep (its counters are valid)
// PG50 (2026-11-08): the ULP did not run before the sleep -> 10 min sleeps (12 V checked at each wake)
// until it runs again; counted, reported at the next full boot
RTC_DATA_ATTR static uint16_t s_ulpFallbacks;
// PG-p23: CAN1 wakes without the engine in the current window, the window start (time()), CAN wake switched off
RTC_DATA_ATTR static uint8_t s_canWakes;
RTC_DATA_ATTR static time_t s_canWinAt;
RTC_DATA_ATTR static uint8_t s_canWakeOff;
RTC_DATA_ATTR static uint8_t s_canArmed;      // ext1 was on for this sleep (for the STANDBY / test lines)

// PG260 (standby.h): the worst battery level since the last engine run / charger, the last alert, parked since
RTC_DATA_ATTR static uint8_t s_battLvl;       // 0 ok, 1 low, 2 critical
RTC_DATA_ATTR static time_t s_battAlertAt;
RTC_DATA_ATTR static time_t s_parkSince;      // first sleep after a run (0 = not known: power-on)
// FN329: the car's levels from the profile; RTC because standbyEarly() checks the battery on a sleep wake before
// profileBegin() runs (0 = power-on, no profile read yet -> the defaults)
RTC_DATA_ATTR static float s_battLowV, s_battCritV;
static volatile uint8_t s_battPend;           // this wake: an alert to send (status line + SMS)
static volatile bool s_battSmsWait;           // the SMS not tried yet - the report waits (max BATT_SMS_WAIT_MS)
static bool s_battLine;
static float s_battV;
#define BATT_SMS_WAIT_MS 120000UL             // registration for the SMS; the modem starts with the report

static char s_wake[48] = "-";
static char s_ulpStats[56];                   // p62: the last sleep's ULP counters ("" = no ULP sleep)
static bool s_parked;
static uint32_t s_otaWaitSince, s_reportAt, s_recAt, s_snupWaitSince;
static bool s_reportFix, s_reportRecDone;
static bool s_lowOn;                   // PG148: 12 V under ENGINE_OFF_VOLTAGE since s_lowSince without a break
static uint32_t s_lowSince;
static float s_lowMin, s_lowMax;
static volatile uint32_t s_testS, s_testAt;   // SLEEP_TEST / SLEEP_ULP from the web
static volatile bool s_testUlp;
static void standbyTestNow(uint32_t seconds, bool ulp);
static bool ulpMeasure(unsigned* sum, uint32_t* raw);

bool standbyParkedBoot() { return s_parked; }
bool standbyBattLow() { return s_battLvl != 0; }   // 28.11.2026: ota.cpp parked OTA check skips a low battery
const char* standbyWakeName() { return s_wake; }
const char* standbyUlpStats() { return s_ulpStats; }

static uint16_t rawX4(float volts) { return (uint16_t)(volts * ADC_12V_FACTOR_SB * 4.0f + 0.5f); }

// ULP: 4 ADC1 ch0 samples summed; sum >= threshold -> wake the chip, else halt until the next period.
// p55 (27.10.2026, as ESP-IDF 4.4 examples/system/ulp_fsm/ulp_adc): WAKE only when the RTC
// controller is ready (RTC_CNTL_RDY_FOR_WAKEUP, else WAKE has no effect - ulp_instruction_set.rst),
// not ready = halt and try at the next period; after WAKE the ULP timer stops (ulp_run starts it again)
// The ULP program (p65, 27.10.2026): every run first forces the SAR ADC power on (SENS_SAR_MEAS_WAIT2_REG
// FORCE_XPD_SAR = 3, sens_reg.h) - without it the ADC instruction hung in deep sleep (car 27.10.2026:
// no ADC = 901 runs in 180 s, ADC without the force = 0 runs; with it: woke at the engine start, low
// 7674 = 9.8 V crank dip). Then 4 ADC1 ch0 samples summed; sum >= threshold and the RTC ready for the
// wake (RTC_CNTL_RDY_FOR_WAKEUP, p55) -> WAKE + ULP timer off; else halt until the next period.
// Counters of one sleep (p62) go to FleetNest at the wake ("ULP n lo hi ov nr wk").
static bool ulpStart(uint16_t thrX4)
{
  static ulp_insn_t prog[96];
  size_t n = 0;
#define ADD(...) do { const ulp_insn_t t_[] = {__VA_ARGS__}; \
    for (size_t i_ = 0; i_ < sizeof(t_) / sizeof(t_[0]) && n < 96; i_++) prog[n++] = t_[i_]; } while (0)
#define INC(word) ADD(I_MOVI(R2, word), I_LD(R1, R2, 0), I_ADDI(R1, R1, 1), I_ST(R1, R2, 0))
  ADD(I_WR_REG(SENS_SAR_MEAS_WAIT2_REG, SENS_FORCE_XPD_SAR_S, SENS_FORCE_XPD_SAR_S + 1, SENS_FORCE_XPD_SAR_PU));
  INC(ULP_RUNS);
  ADD(I_MOVI(R3, 0),
      I_ADC(R1, 0, 0), I_ADDR(R3, R3, R1),
      I_ADC(R1, 0, 0), I_ADDR(R3, R3, R1),
      I_ADC(R1, 0, 0), I_ADDR(R3, R3, R1),
      I_ADC(R1, 0, 0), I_ADDR(R3, R3, R1),
      I_MOVI(R2, ULP_LAST), I_ST(R3, R2, 0),
      I_MOVI(R2, ULP_MIN), I_LD(R0, R2, 0),
      I_SUBR(R0, R3, R0),                  // sum - min: overflow = a new minimum
      M_BXF(10), M_BX(11),
      M_LABEL(10), I_ST(R3, R2, 0),
      M_LABEL(11),
      I_MOVI(R2, ULP_MAX), I_LD(R0, R2, 0),
      I_SUBR(R0, R0, R3),                  // max - sum: overflow = a new maximum
      M_BXF(12), M_BX(13),
      M_LABEL(12), I_ST(R3, R2, 0),
      M_LABEL(13),
      I_MOVI(R2, ULP_THR), I_LD(R0, R2, 0),
      I_SUBR(R0, R3, R0),                  // sum - threshold: overflow = below
      M_BXF(1));
  INC(ULP_OVER);
  ADD(I_RD_REG(RTC_CNTL_LOW_POWER_ST_REG, RTC_CNTL_RDY_FOR_WAKEUP_S, RTC_CNTL_RDY_FOR_WAKEUP_S),
      I_ANDI(R0, R0, 1),
      M_BXZ(2));                           // not ready for the wake: next period
  INC(ULP_WAKES);
  ADD(I_WAKE(),
      I_END(),                             // ULP timer off - the woken chip takes over
      M_LABEL(1),
      I_HALT(),
      M_LABEL(2));
  INC(ULP_NRDY);
  ADD(I_HALT());
#undef ADD
#undef INC
  if (n >= 96) return false;
  RTC_SLOW_MEM[ULP_THR] = thrX4;
  RTC_SLOW_MEM[ULP_LAST] = 0;
  RTC_SLOW_MEM[ULP_RUNS] = 0; RTC_SLOW_MEM[ULP_MIN] = 0xFFFF; RTC_SLOW_MEM[ULP_MAX] = 0;
  RTC_SLOW_MEM[ULP_OVER] = 0; RTC_SLOW_MEM[ULP_NRDY] = 0; RTC_SLOW_MEM[ULP_WAKES] = 0;
  // Arduino 3 / ESP-IDF 5.5 (NAVRH 9, 2026-11-05): the old adc1_config_* / adc1_ulp_enable (driver/adc.h) is the
  // legacy ADC driver - linked together with the new one of analogRead() ESP-IDF stops the chip at boot
  // ("CONFLICT! driver_ng is not allowed to be used with the legacy driver", adc_legacy.c:906-921). ulp_adc_init()
  // gives ADC1 to the ULP through the new driver; ADC1 must be free first: analogRead(36) holds it until the pin is
  // released (perimanClearPinBus -> adcDetachBus deletes the unit, esp32-hal-adc.c:82-101). Same input and scale as
  // before: ADC1 channel 0 (GPIO 36), 12 bit, 11 dB (= ADC_ATTEN_DB_12 in ESP-IDF 5, the same setting renamed).
  perimanClearPinBus(36);
  ulp_adc_cfg_t acfg = {};
  acfg.adc_n = ADC_UNIT_1;
  acfg.channel = ADC_CHANNEL_0;
  acfg.atten = ADC_ATTEN_DB_12;
  acfg.width = ADC_BITWIDTH_12;
  acfg.ulp_mode = ADC_ULP_MODE_FSM;
  if (ulp_adc_init(&acfg) != ESP_OK) return false;
  if (ulp_process_macros_and_load(ULP_PROG, prog, &n) != ESP_OK) return false;
  ulp_set_wakeup_period(0, STANDBY_ULP_PERIOD_US);
  if (ulp_run(ULP_PROG) != ESP_OK) return false;
  return esp_sleep_enable_ulp_wakeup() == ESP_OK;
}

// PG50: the ULP stopped and ADC1 back to analogRead (a run in progress ends within 250 ms)
static void ulpStop()
{
  ulp_timer_stop();
  delay(250);
  ulp_adc_deinit();
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ULP);
}

// PG50: start the ULP and see it run (its run counter moves) while still awake - up to ULP_TRIES times
static bool ulpStartChecked(uint16_t thrX4)
{
  for (int i = 0; i < ULP_TRIES; i++) {
    if (ulpStart(thrX4)) {
      for (uint32_t t = millis(); millis() - t < ULP_CHECK_MS; delay(20))
        if ((RTC_SLOW_MEM[ULP_RUNS] & 0xFFFF) > 0) return true;
    }
    ulpStop();
  }
  return false;
}

// deep sleep until the 12 V rises (ULP) or the parked report is due (timer); no return
static void sleepNow(bool ulp, uint32_t forceSeconds = 0)
{
  time_t now = time(nullptr);
  uint32_t secs = forceSeconds;
  if (!secs) {
    long left = (long)(s_nextReport - now);
    secs = left < 10 ? 10 : (uint32_t)left;
  }
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  s_ulpArmed = 0;
  if (ulp && ulpStartChecked(rawX4(ENGINE_OFF_VOLTAGE) + s_thrRaise)) {
    s_ulpArmed = 1;
  } else if (ulp) {                    // PG50: no ULP -> the 12 V is checked by the timer every 10 min
    nbout.println("[STANDBY] ULP not running - timer 10 min");
    if (s_ulpFallbacks < 0xFFFF) s_ulpFallbacks++;
    if (!forceSeconds && secs > ULP_FALLBACK_S) secs = ULP_FALLBACK_S;
  }
  // PG-p23: CAN1 RX low now = the bus is not idle (or the RX is stuck) - ext1 would wake at once, so not armed
  s_canArmed = 0;
  if (!s_canWakeOff && gpio_get_level((gpio_num_t)CAN_WAKE_GPIO) == 1 &&
      esp_sleep_enable_ext1_wakeup(1ULL << CAN_WAKE_GPIO, ESP_EXT1_WAKEUP_ALL_LOW) == ESP_OK)
    s_canArmed = 1;
  // PG260: critical battery - no 3 h report any more, only the ULP (engine / charger >= 12.8 V) or CAN wakes it.
  // Not without a running ULP (PG50 10 min checks stay) and not for a forced test sleep.
  if (s_battLvl >= 2 && s_ulpArmed && !forceSeconds) secs = 0;
  if (secs) esp_sleep_enable_timer_wakeup((uint64_t)secs * 1000000ULL);
  lastStep("deep sleep %lus", (unsigned long)secs);
  nbout.printf("[STANDBY] deep sleep %lu s%s%s\n", (unsigned long)secs, ulp ? " + ULP 12 V" : "",
                s_canArmed ? " + CAN1" : "");
  Serial.flush();
  esp_deep_sleep_disable_rom_logging();
  esp_deep_sleep_start();
}

static void standbyEarlyWake();

// every return from here is a full boot (a sleep again does not return): the fallback count was reported
void standbyEarly()
{
  if (esp_reset_reason() != ESP_RST_DEEPSLEEP) return;
  standbyEarlyWake();
  s_ulpFallbacks = 0;
}

static void standbyEarlyWake()
{
  // PG50: the ULP never runs while the chip is awake - stopped before the first analogRead of this boot
  // (after a VOLTAGE wake it has stopped itself with I_END, after a timer wake it was still running)
  ulp_timer_stop();
  delay(250);
  // PG-p23: an ext1 pin stays an RTC IO after the wake (ESP-IDF sleep_modes docs: rtc_gpio_deinit before it is used
  // as a digital pin again) - the TWAI driver reads CAN1 RX through the GPIO matrix
  if (s_canArmed) { rtc_gpio_deinit((gpio_num_t)CAN_WAKE_GPIO); s_canArmed = 0; }
  esp_sleep_wakeup_cause_t c = esp_sleep_get_wakeup_cause();
  unsigned ulpSum = RTC_SLOW_MEM[ULP_LAST] & 0xFFFF;   // the ULP's last 4-sample sum
  if (s_ulpArmed)                     // runs, min/max sum, sums >= threshold, not ready, WAKE issued
    snprintf(s_ulpStats, sizeof(s_ulpStats), "ULP n=%u lo=%u hi=%u ov=%u nr=%u wk=%u",
             (unsigned)(RTC_SLOW_MEM[ULP_RUNS] & 0xFFFF), (unsigned)(RTC_SLOW_MEM[ULP_MIN] & 0xFFFF),
             (unsigned)(RTC_SLOW_MEM[ULP_MAX] & 0xFFFF), (unsigned)(RTC_SLOW_MEM[ULP_OVER] & 0xFFFF),
             (unsigned)(RTC_SLOW_MEM[ULP_NRDY] & 0xFFFF), (unsigned)(RTC_SLOW_MEM[ULP_WAKES] & 0xFFFF));
  s_ulpArmed = 0;
  if (s_ulpFallbacks && !s_ulpStats[0])
    snprintf(s_ulpStats, sizeof(s_ulpStats), "ULP NOT RUNNING before sleep fallbacks=%u", (unsigned)s_ulpFallbacks);
  if (s_ulpTest) {                    // SLEEP_ULP: report and boot, whatever woke it
    s_ulpTest = 0;
    snprintf(s_wake, sizeof(s_wake), "ULP_TEST %s ulp=%u v=%.2f", c == ESP_SLEEP_WAKEUP_ULP ? "ULP" :
             c == ESP_SLEEP_WAKEUP_TIMER ? "TIMER" : c == ESP_SLEEP_WAKEUP_EXT1 ? "CAN" : "OTHER", ulpSum, read12V());
    return;
  }
  if (c == ESP_SLEEP_WAKEUP_EXT1) {   // PG-p23: CAN1 woke (door / unlock) - always a full boot, the car is awake
    time_t now = time(nullptr);
    if (!s_canWinAt || now - s_canWinAt > CAN_WAKE_WIN_S) { s_canWinAt = now; s_canWakes = 0; }
    if (s_canWakes < 0xFF) s_canWakes++;
    if (s_canWakes > CAN_WAKE_MAX) s_canWakeOff = 1;   // reset by the engine (standbyTick) or the report wake
    snprintf(s_wake, sizeof(s_wake), "CAN n=%u v=%.2f%s", (unsigned)s_canWakes, read12V(), s_canWakeOff ? " off" : "");
    return;
  }
  if (c == ESP_SLEEP_WAKEUP_ULP) {
    // the second reading (v1F: two readings >= ENGINE_OFF_VOLTAGE 5 s apart); the ULP gave the first
    float v1 = read12V();
    bool ok = v1 >= ENGINE_OFF_VOLTAGE;
    if (ok) { delay(5000); ok = read12V() >= ENGINE_OFF_VOLTAGE; }
    if (!ok) {
      if (++s_falseWakes >= FALSE_WAKES_RAISE && s_thrRaise < rawX4(2.0f))
        s_thrRaise += rawX4(FALSE_WAKE_RAISE_V);   // ULP and analogRead differ: the ULP asks higher
      sleepNow(true);
    }
    s_falseWakes = 0;
    s_thrRaise = 0;
    snprintf(s_wake, sizeof(s_wake), "VOLTAGE ulp=%u", ulpSum);
  } else if (c == ESP_SLEEP_WAKEUP_TIMER) {
    // PG50: a 10 min fallback wake (no ULP): 12 V above the engine-off level -> a normal boot (the engine may
    // run), else sleep again at once (the ULP is tried again) until the report is due
    if (s_ulpFallbacks && (long)(s_nextReport - time(nullptr)) > 10) {
      if (read12V() < ENGINE_OFF_VOLTAGE) sleepNow(true);
      snprintf(s_wake, sizeof(s_wake), "VOLTAGE_POLL v=%.2f", read12V());
      return;
    }
    if ((long)(s_nextReport - time(nullptr)) > 10) {   // a SLEEP_TEST wake, not the report
      snprintf(s_wake, sizeof(s_wake), "TEST");
      return;
    }
    s_parked = true;
    s_canWakeOff = 0; s_canWakes = 0;  // PG-p23: the 3 h report gives the CAN wake a new chance
    // PG260: the resting voltage now - nothing started yet (modem, WiFi off)
    s_battV = read12V();
    float lowV = s_battLowV > 0 ? s_battLowV : BATT_LOW_V, critV = s_battCritV > 0 ? s_battCritV : BATT_CRIT_V;
    uint8_t lvl = s_battV < critV ? 2 : s_battV < lowV ? 1 : 0;
    time_t now = time(nullptr);
    if (lvl && (lvl > s_battLvl || now - s_battAlertAt >= BATT_REPEAT_S)) { s_battPend = lvl; s_battSmsWait = true; }
    if (lvl > s_battLvl) s_battLvl = lvl;
    snprintf(s_wake, sizeof(s_wake), "REPORT");
  }
}

// CAN1 silent for ms (no frame since boot counts from the boot)
static uint32_t canQuietMs()
{
  Can1Stats s = can1Stats();
  return millis() - (s.lastFrameMs ? s.lastFrameMs : 0);
}

static void goStandby()
{
  char m[160];                        // PG-p23: wake text (<= 47) + canwake
  float v = read12V();
  s_nextReport = time(nullptr) + STANDBY_REPORT_S;
  if (!s_parkSince) s_parkSince = time(nullptr);   // PG260: "parked since" for the battery alert
  snprintf(m, sizeof(m), "STANDBY v=%.2f low=%.2f-%.2f/%lus quiet=%lus wake=%s next_report=%ds canwake=%s", v,
           s_lowMin, s_lowMax, (unsigned long)((millis() - s_lowSince) / 1000),
           (unsigned long)(canQuietMs() / 1000), s_wake, STANDBY_REPORT_S,
           s_canWakeOff ? "off" : gpio_get_level((gpio_num_t)CAN_WAKE_GPIO) ? "on" : "rx_low");
  logNetEvent(m);
  telemetryCellOff();
  prepareRestart("STANDBY");          // sniff file closed, queue saved, SD log synced
  txqSleepSave();                     // PG223: unconfirmed records into the internal flash
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  sleepNow(true);
}

// p59: the tests from FleetNest (cell or WiFi) - CMD=ULP_READ | STANDBY? | SLEEP_ULP=<10..600>;
// run from loop() like the web ones, the answer = one PID 0x399 line "CMD <command> ..." (<= 60 chars:
// CStorage::log byte buffer). The server resends until it sees the answer or the BOOT wake=ULP_TEST
// line, so a SLEEP_ULP within 5 min after a ULP_TEST wake is not done again.
static volatile uint8_t s_remote;      // 1 ULP_READ, 2 STANDBY?

void standbyRemote(const char* cmd)
{
  if (!strcmp(cmd, "ULP_READ")) { s_remote = 1; return; }
  if (!strcmp(cmd, "STANDBY?")) { s_remote = 2; return; }
  if (!strncmp(cmd, "GPS_TEST=", 9)) {   // p66: timer sleep <s>, then GNSS start N / H / C, TTFF reported
    char* e = nullptr;
    unsigned long sec = strtoul(cmd + 9, &e, 10);
    char mode = (e && *e == ',') ? e[1] : 'N';
    char m[64];
    if (sec < 30 || sec > 3600 || (mode != 'N' && mode != 'H' && mode != 'C'))
      snprintf(m, sizeof(m), "CMD %s ERR 30..3600 s, N|H|C", cmd);
    else {                             // no "not again" guard: FleetNest resends GPS_TEST only after 3900 s
      telemetryGpsStartNext(mode);
      standbyTest(sec, true);          // timer + ULP: an engine start wakes it too (27.10.2026)
      snprintf(m, sizeof(m), "CMD %s sleep in ~2 s", cmd);
    }
    statusLine(m);
    return;
  }
  if (strncmp(cmd, "SLEEP_ULP=", 10)) return;
  unsigned long sec = strtoul(cmd + 10, nullptr, 10);
  char m[64];
  if (sec < 10 || sec > 600) snprintf(m, sizeof(m), "CMD %s ERR 10..600 s", cmd);
  else if (!strncmp(s_wake, "ULP_TEST", 8) && millis() < 300000UL)
    snprintf(m, sizeof(m), "CMD %s not again, woke %lus ago", cmd, (unsigned long)(millis() / 1000));
  else {
    standbyTest(sec, true);
    snprintf(m, sizeof(m), "CMD %s sleep in ~2 s", cmd);
  }
  statusLine(m);
}

static void remoteTick()
{
  uint8_t r = s_remote;
  if (!r) return;
  s_remote = 0;
  char m[64];
  if (r == 1) {
    unsigned sum;
    uint32_t raw;
    if (!ulpMeasure(&sum, &raw)) snprintf(m, sizeof(m), "CMD ULP_READ ERR ULP start");
    else if (sum == 0xFFFF) snprintf(m, sizeof(m), "CMD ULP_READ ulp=none ard=%.2fV(%lu)",
                                     raw / 4.0f / ADC_12V_FACTOR_SB, (unsigned long)raw);
    else snprintf(m, sizeof(m), "CMD ULP_READ ulp=%.2fV(%u) ard=%.2fV(%lu)", sum / 4.0f / ADC_12V_FACTOR_SB,
                  sum, raw / 4.0f / ADC_12V_FACTOR_SB, (unsigned long)raw);
  } else {
    snprintf(m, sizeof(m), "CMD STANDBY? v=%.2f eng=%d wake=%s", read12V(), telemetryEngineOn() ? 1 : 0, s_wake);
  }
  statusLine(m);
}

// CD7 F (28.11.2026, Vojtech "cd7 áno"): with DEBUG=1 which condition keeps the box awake - one line when it changes
// (J0 27.11.: slept early during a sniff upload; which condition let it sleep was not in any log).
static void sbWhy(const char* why, float v)
{
  static const char* last;
  if (why == last) return;
  last = why;
  dbgout.printf("[STANDBY] %s v=%.2f quiet=%lus\n", why, v, (unsigned long)(canQuietMs() / 1000));
}

void standbyTick()
{
  remoteTick();
#ifdef TEST_SLEEP_BACKLOG
  // bench build only (PG223, 14.11.2026): the sleep test waits 28 s and nothing is sent for the last 25 s, so the
  // box falls asleep with ~25 unconfirmed records - on the bench the modem delivers everything before the sleep
  // and txqSleepSave() had nothing to save ("TXQ sleep n=0", boots 41 and 43)
  if (s_testS) g_txqTestHold = millis() - s_testAt > 3000;
#ifdef TEST_FULLQ
  // bench build only (15.11.2026, Vojtech "1 mozes" + "Ok"): the sleep save of a FULL 1 MB queue - never measured,
  // the estimate was <= 26 s. Nothing is sent until the queue is >= 95 % used (max 3 h), then the test sleep. The
  // progress goes to the debug log only: status lines are records and wait in the held queue too.
  if (s_testS) {
    static uint32_t lastTen = 0xFF;
    uint32_t p = txqUsedPercent();
    if (p / 10 != lastTen) { lastTen = p / 10; nbout.printf("[TEST] FULLQ %u%% after %lus\n", (unsigned)p, (unsigned long)((millis() - s_testAt) / 1000)); }
    if (p >= 95 || millis() - s_testAt > 3UL * 3600UL * 1000UL) standbyTestNow(s_testS, s_testUlp);
  }
#else
  if (s_testS && millis() - s_testAt > 28000) standbyTestNow(s_testS, s_testUlp);
#endif
#else
  if (s_testS && millis() - s_testAt > 2000) standbyTestNow(s_testS, s_testUlp);   // the HTTP answer went out first
#endif
  if (!STANDBY_AUTO) return;          // 21.10.2026: the ULP did not wake at the engine start - off until tested
  static uint32_t lastCheck;
  if (millis() - lastCheck < 1000) return;
  lastCheck = millis();
  float v = read12V();
  if (telemetryEngineOn()) {
    s_parked = false;                 // driven off during the parked report: a normal boot now
    s_canWakeOff = 0; s_canWakes = 0; // PG-p23: an engine run = the CAN wakes were real
  }
  if (v >= 7.0f && (telemetryEngineOn() || v >= ENGINE_OFF_VOLTAGE)) {   // PG260: engine / charger = battery OK again
    s_parkSince = 0;
    if (s_battLvl) {
      char m[40];
      snprintf(m, sizeof(m), "OK BATT %s v=%.2f", s_battLvl >= 2 ? "critical" : "low", v);
      statusLine(m);
      s_battLvl = 0; s_battAlertAt = 0; s_battPend = 0; s_battSmsWait = false;
    }
  }
  if (s_battPend && !s_battLine) {    // PG260: the line once per alert wake (loop context, the queue is up)
    s_battLine = true;
    s_battAlertAt = time(nullptr);
    char m[57];
    snprintf(m, sizeof(m), "ERR BATT %s %.2fV parked %luh", s_battPend >= 2 ? "critical" : "low", s_battV,
             s_parkSince ? (unsigned long)((time(nullptr) - s_parkSince) / 3600) : 0UL);
    statusLine(m);
  }
  if (v < 7.0f || telemetryEngineOn() || v >= ENGINE_OFF_VOLTAGE) {   // bench / engine / charging
    s_lowOn = false;                  // PG148: one reading at or above = the 10 s start again
    s_otaWaitSince = s_snupWaitSince = 0;   // 28.11.2026: a new parking = the full OTA / sniff-upload wait again
    sbWhy(telemetryEngineOn() ? "awake: engine" : v < 7.0f ? "awake: bench (<7 V)" : "awake: voltage >= 12.8", v);
    return;
  }
  if (!s_lowOn) { s_lowOn = true; s_lowSince = millis(); s_lowMin = s_lowMax = v; }
  if (v < s_lowMin) s_lowMin = v;
  if (v > s_lowMax) s_lowMax = v;
  if (millis() - s_lowSince < STANDBY_LOW_MS) { sbWhy("awake: low < 10 s", v); return; }   // PG148: a single low reading is not a sleep (standby.h)
  uint32_t need = s_parked ? 10000UL : STANDBY_QUIET_MS;   // the parked report: the car is asleep anyway
  if (canQuietMs() < need) {
    // 28.11.2026 (Vojtech "1 áno", code review 27.11.): the waits below started once per boot and were never cleared -
    // after a drive in the same boot (no sleep between) the next parking slept at once in the middle of an OTA
    // download / sniff upload. Removing this = the same.
    s_otaWaitSince = s_snupWaitSince = 0;
    sbWhy("awake: CAN not quiet", v);
    return;
  }
  if (s_parked) {
    sbWhy("parked report", v);
    uint32_t up = millis() / 1000;
    if (!s_reportFix && up < STANDBY_REPORT_GPS_S) {
      static uint32_t lastPoll;
      if (millis() - lastPoll >= 5000) { lastPoll = millis(); s_reportFix = telemetryPollFix(); }
      if (!s_reportFix) return;
    }
    if (!s_reportAt) {
      s_reportAt = millis();
      telemetryRecordNow();           // the parked record (position if there is a fix, 12 V)
      return;
    }
    if (!s_reportRecDone) {
      if (!telemetryRecordDone()) return;
      s_reportRecDone = true;
      s_recAt = millis();
    }
    if (txqPending() && millis() - s_recAt < STANDBY_REPORT_SEND_S * 1000UL) return;
  }
  // PG147: no deep sleep while a new build waits for its server login - the wake would boot the previous build
  // (bootloader: reset in PENDING_VERIFY = ABORTED); otaverify.cpp goes back by itself after 15 min
  if (otaVerifyPending()) { sbWhy("awake: new build waits for login", v); return; }
  if (s_battSmsWait && s_parked && millis() - s_reportAt < BATT_SMS_WAIT_MS) return;   // PG260: the SMS first
  if (otaBusy()) {
    if (!s_otaWaitSince) s_otaWaitSince = millis();
    if (millis() - s_otaWaitSince < STANDBY_OTA_WAIT_MS) { sbWhy("awake: OTA download", v); return; }
  } else {
    s_otaWaitSince = 0;
  }
  // PG340: a sniff file being sent on WiFi (ota.cpp sniffUpTick) - at most STANDBY_SNIFFUP_WAIT_MS, then sleep anyway;
  // the rest goes at the next WiFi. Why: Vojtech 24.11.2026 - a drive's sniff (50-75 MB, ~5-8 min) must arrive.
  // Not with a low battery (s_battLvl, PG260): the sniff waits for the next parking - Vojtech 27.11.2026 "1 oprav"
  // after J0 "ERR BATT low 12.10V parked 44h" the same day (20 min awake = 0,03-0,06 Ah, MERANIA.md 0,1-0,17 A).
  if (otaSniffUpBusy() && !s_battLvl) {
    if (!s_snupWaitSince) s_snupWaitSince = millis();
    if (millis() - s_snupWaitSince < STANDBY_SNIFFUP_WAIT_MS) { sbWhy("awake: sniff upload", v); return; }
  }
  sbWhy("sleep now", v);
  goStandby();
}

void standbyTest(uint32_t seconds, bool ulp) { s_testUlp = ulp; s_testS = seconds; s_testAt = millis(); }   // web: runs from loop()

static void standbyTestNow(uint32_t seconds, bool ulp)
{
  char m[64];
  snprintf(m, sizeof(m), "STANDBY TEST %lus %s canwake=%s", (unsigned long)seconds, ulp ? "ULP + timer" : "(timer only)",
           s_canWakeOff ? "off" : gpio_get_level((gpio_num_t)CAN_WAKE_GPIO) ? "on" : "rx_low");
  logNetEvent(m);
  if (s_nextReport < time(nullptr) + (time_t)seconds + 60) s_nextReport = time(nullptr) + STANDBY_REPORT_S;
  telemetryCellOff();
  prepareRestart("SLEEP_TEST");
  txqSleepSave();                     // PG223
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  s_ulpTest = ulp ? 1 : 0;
  sleepNow(ulp, seconds);
}

// ULP_READ: the ULP measures while the chip is awake (threshold never reached = no wake), 1 s;
// its 4-sample sum next to analogRead - the same input and scale? (21.10.2026)
static bool ulpMeasure(unsigned* sum, uint32_t* raw)   // false = the ULP did not start
{
  RTC_SLOW_MEM[ULP_LAST] = 0xFFFF;
  if (!ulpStart(0xFFFF)) return false;
  delay(1100);
  ulp_timer_stop();
  delay(250);                          // a run in progress ends
  *sum = RTC_SLOW_MEM[ULP_LAST] & 0xFFFF;
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ULP);
  ulp_adc_deinit();                    // ADC1 back to analogRead (it takes the unit again at the next call)
  *raw = 0;
  for (int i = 0; i < 4; i++) *raw += analogRead(36);
  return true;
}

int standbyUlpRead(char* buf, int cap)
{
  unsigned sum;
  uint32_t raw;
  if (!ulpMeasure(&sum, &raw)) return snprintf(buf, cap, "ERR ULP start");
  return snprintf(buf, cap, "ulp_sum4=%u%s ulp_v=%.2f arduino_sum4=%lu v=%.2f thr_sum4=%u",
                  sum, sum == 0xFFFF ? " (ULP wrote nothing)" : "", sum / 4.0f / ADC_12V_FACTOR_SB,
                  (unsigned long)raw, raw / 4.0f / ADC_12V_FACTOR_SB, (unsigned)rawX4(ENGINE_OFF_VOLTAGE));
}

int standbyStatus(char* buf, int cap)
{
  return snprintf(buf, cap, "wake=%s parked=%d v=%.2f engine=%d can_quiet_s=%lu need_s=%lu ota_busy=%d "
                  "next_report_in=%lds false_wakes=%u thr_raise=%u ulp_last=%u",
                  s_wake, s_parked ? 1 : 0, read12V(), telemetryEngineOn() ? 1 : 0,
                  (unsigned long)(canQuietMs() / 1000),
                  (unsigned long)((s_parked ? 10000UL : STANDBY_QUIET_MS) / 1000), otaBusy() ? 1 : 0,
                  s_nextReport ? (long)(s_nextReport - time(nullptr)) : -1L, (unsigned)s_falseWakes,
                  (unsigned)s_thrRaise, (unsigned)(RTC_SLOW_MEM[ULP_LAST] & 0xFFFF));
}

// PG260 (standby.h)
uint8_t standbyBattPending(char* sms, int cap, const char* devid)
{
  if (!s_battSmsWait || !s_battPend) return 0;
  unsigned long h = s_parkSince ? (unsigned long)((time(nullptr) - s_parkSince) / 3600) : 0;
  char park[24];
  if (!s_parkSince) snprintf(park, sizeof(park), "?");
  else if (h >= 48) snprintf(park, sizeof(park), "%lu dni", h / 24);
  else snprintf(park, sizeof(park), "%lu h", h);
  // GSM 7-bit only (no diacritics): one SMS, any phone
  if (s_battPend >= 2)
    snprintf(sms, cap, "NestBox %s: KRITICKA bateria %.1f V, auto stoji %s. Box prestava hlasit polohu. Nastartujte.",
             devid, s_battV, park);
  else
    snprintf(sms, cap, "NestBox %s: slaba bateria %.1f V, auto stoji %s. Nastartujte.", devid, s_battV, park);
  return s_battPend;
}

void standbyBattLimits(float low, float crit)
{
  // a typo in FleetNest must not silence the alert or send an SMS every wake: 10-14 V, critical below low
  if (!(low >= 10.0f && low <= 14.0f && crit >= 10.0f && crit < low)) { low = BATT_LOW_V; crit = BATT_CRIT_V; }   // also NaN
  s_battLowV = low;
  s_battCritV = crit;
}

void standbyBattSmsDone() { s_battSmsWait = false; }
