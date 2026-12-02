// see teleclient.h - the logic is NestBox_v1F TeleClientUDP, link-neutral
#include "part.h"
#include "dbglog.h"
#include "errreport.h"
#include "teleclient.h"
#include "netlink.h"
#include "netlog.h"                  // PG101: nbout = Serial + /api/serial
#include "store.h"
#include "txqueue.h"
#include "udpmsg.h"
#include "sniff.h"
#include "nbread.h"
#include "standby.h"
#include "cardecode.h"
#include "ota.h"
#include "clocktrust.h"                // PG259
#include <sys/time.h>

void telemetrySetVehicle(const char* p);   // telemetry.cpp
bool telemetryCal12V(const char* arg, char* out, int cap);   // PG285 telemetry.cpp
const char* telemetryVin();                // PG233
#include "install.h"                       // PG233: INST=0
bool webSetPassword(const char* pw);       // web.cpp (K13)
void webSetApAllowed(bool on);            // web.cpp (K12 switch)
bool wifiRequest(bool on);                // main.cpp (PG65)

extern const char FW_BUILD_STR[];
// CD21 (2.12.2026, FN355): the login sends the build kind as ota.cpp OTA_VARIANT does - FleetNest keeps it in
// Device.variant and the OTA push watcher reads it there (one place, Vojtech 2.12.: "nie je to už vo fleetnest?")
#if NB_PROBE
#define FIRMWARE_VARIANT "NestBox_v2O_probe"
#elif NB_TEST_BUILD
#define FIRMWARE_VARIANT "NestBox_v2O_test"
#else
#define FIRMWARE_VARIANT "NestBox_v2O"
#endif

char devid[12];

// v1F genDeviceID(): 8 characters from the eFuse MAC (B, D, I, O never used)
void genDeviceID(char* buf)
{
  uint64_t seed = ESP.getEfuseMac() >> 8;
  for (int i = 0; i < 8; i++, seed >>= 5) {
    byte x = (byte)seed & 0x1f;
    if (x >= 10) {
      x = x - 10 + 'A';
      switch (x) {
        case 'B': x = 'W'; break;
        case 'D': x = 'X'; break;
        case 'I': x = 'Y'; break;
        case 'O': x = 'Z'; break;
      }
    } else {
      x += '0';
    }
    buf[i] = x;
  }
  buf[8] = 0;
}

static uint16_t hex2uint16(const char* p)
{
  uint16_t v = 0;
  for (int i = 0; i < 4 && p[i]; i++) {
    char c = p[i];
    int d = (c >= '0' && c <= '9') ? c - '0' : (c >= 'A' && c <= 'F') ? c - 'A' + 10 :
            (c >= 'a' && c <= 'f') ? c - 'a' + 10 : -1;
    if (d < 0) break;
    v = (v << 4) | d;
  }
  return v;
}

bool TeleClientUDP::notify(uint8_t event, const char* payload)
{
  if (!link) return false;
  char buf[48];
  char cache[192];                              // PG233: the login with VIN= is ~25 bytes longer
  CStorageRAM netbuf;
  netbuf.init(cache, sizeof(cache));
  netbuf.header(devid);
  netbuf.dispatch(buf, sprintf(buf, "EV=%X", (unsigned)event));
  netbuf.dispatch(buf, sprintf(buf, "TS=%lu", (unsigned long)millis()));
  netbuf.dispatch(buf, sprintf(buf, "ID=%s", devid));
  if (payload) netbuf.dispatch(payload, strlen(payload));
  netbuf.tailer();
  for (int attempts = 0; attempts < 3; attempts++) {
    if (!link->send(netbuf.buffer(), netbuf.length())) break;
    if (event == EVENT_ACK) return true;
    int n = link->receive(m_rx, sizeof(m_rx) - 1, 3000);
    if (n <= 0) {
      nbout.println("[UDP] Timeout");
      logNetEvent("NET UDP_TIMEOUT");
      errReport("NET", "udp", "timeout");     // PG149: before only in the SD log
      continue;
    }
    m_rx[n] = 0;
    rxBytes += n;
    UdpRx rx;
    rx.self = this;
    rx.want = event;
    int bad = 0;
    udpSplit(m_rx, n, udpOnMessage, &rx, &bad);
    if (!rx.found) {
      nbout.printf("[UDP] %s %s\n", bad ? "Checksum mismatch:" : "Invalid reply:", m_rx);
      logNetEvent(bad ? "NET UDP_CHECKSUM_MISMATCH" : "NET UDP_INVALID_REPLY");
      errReport("NET", "udp", bad ? "checksum" : "badreply");
      continue;
    }
    errOk("NET", "udp");
    char* data = rx.reply;
    if (event == EVENT_LOGIN) {
      char* p = strstr(data, "TM=");            // the server's clock
      if (p) clockSetFrom((time_t)atol(p + 3), "login");   // PG259: also marks the clock trusted
      p = strstr(data, "SN=");
      if (p) {
        char* q = strchr(p, ',');
        if (q) *q = 0;
      }
      feedid = hex2uint16(data);
      login = true;
    } else if (event == EVENT_LOGOUT) {
      login = false;
    }
    return true;
  }
  return false;
}

// PG204: an event packet as notify() builds it, not sent - for the WiFi test beside the modem (WifiLink::probe)
int TeleClientUDP::eventPacket(uint8_t event, char* out, int cap)
{
  char buf[48];
  char cache[160];
  CStorageRAM netbuf;
  netbuf.init(cache, sizeof(cache));
  netbuf.header(devid);
  netbuf.dispatch(buf, sprintf(buf, "EV=%X", (unsigned)event));
  netbuf.dispatch(buf, sprintf(buf, "TS=%lu", (unsigned long)millis()));
  netbuf.dispatch(buf, sprintf(buf, "ID=%s", devid));
  netbuf.tailer();
  int n = netbuf.length();
  if (n <= 0 || n > cap) return 0;
  memcpy(out, netbuf.buffer(), n);
  return n;
}

bool TeleClientUDP::connect(bool quick)
{
  if (!link || !link->up()) return false;
  if (quick) return link->open(SERVER_HOST, SERVER_PORT);
  uint8_t event = login ? EVENT_RECONNECT : EVENT_LOGIN;
  bool success = false;
  for (int attempts = 0; attempts < 3; attempts++) {
    char diag[72];
    snprintf(diag, sizeof(diag), "%s %s %s:%u attempt=%d", event == EVENT_LOGIN ? "LOGIN" : "RECONNECT",
             link->name(), SERVER_HOST, (unsigned)SERVER_PORT, attempts);
    nbout.println(diag);
    logNetEvent(diag);
    if (!link->open(SERVER_HOST, SERVER_PORT)) {
      logNetEvent("NET OPEN_FAIL");
      errReport("NET", "open", link->name());
      delay(1000);
      continue;
    }
    // LOGIN carries the build (OTA ordering) and the variant (which hardware/firmware line)
    // PG233: + VIN=<17> once the box has read it (FleetNest FN245 offers the car with that VIN)
    char fw[112];
    if (event == EVENT_LOGIN) {
      int n = snprintf(fw, sizeof(fw), "FW=%s,VARIANT=%s", FW_BUILD_STR, FIRMWARE_VARIANT);
      if (telemetryVin()[0]) snprintf(fw + n, sizeof(fw) - n, ",VIN=%s", telemetryVin());
    }
    if (!notify(event, event == EVENT_LOGIN ? fw : 0)) {
      link->close();
      logNetEvent("NET NOTIFY_TIMEOUT");
      continue;
    }
    logNetEvent("NET NOTIFY_OK");
    success = true;
    break;
  }
  if (!success) {
    nbResolveForget();                         // PG249: the next login asks DNS again
    logNetEvent("NET CONNECT_FAILED_ALL_ATTEMPTS");
    errReport("NET", "connect", link->name());
  } else {
    errOk("NET", "open");
    errOk("NET", "connect");
  }
  if (event == EVENT_LOGIN) startTime = millis();
  if (success) lastSyncTime = millis();
  return success;
}

bool TeleClientUDP::ping()
{
  bool success = false;
  for (int n = 0; n < 3 && !success; n++) {
    success = link && link->open(SERVER_HOST, SERVER_PORT);
    if (success) {
      if ((success = notify(EVENT_PING))) break;
      link->close();
      delay(1000);
    }
  }
  if (success) lastSyncTime = millis();
  return success;
}

bool TeleClientUDP::transmit(const char* packet, unsigned int size)
{
  if (!link || !link->send(packet, size)) return false;
  txBytes += size;
  txCount++;
  dbgout.printf("[%s] %u bytes sent\n", link->name(), size);   // PG270: detail, only with DEBUG=1
  return true;
}

// one server message (checksum checked): ACK, command, the awaited reply, or a sync
void TeleClientUDP::onMessage(char* msg, UdpRx* rx)
{
  if (!strncmp(msg, "1#ACK=", 6)) {             // after the records are stored
    txqOnAck(strtoul(msg + 6, 0, 10));
    lastSyncTime = millis();
    return;
  }
  char* p = strstr(msg, "EV=");
  if (!p) return;
  int eventID = atoi(p + 3);
  if (eventID == EVENT_COMMAND) {
    char* cmdp = strstr(msg, "CMD=");
    if (cmdp && !strncmp(cmdp + 4, "OTA_READY", 9)) {
      nbout.println("[UDP] CMD:OTA_READY");
      logNetEvent("NET CMD_OTA_READY");
      otaReadyRequested();
    }
    if (cmdp && !strncmp(cmdp + 4, "WIFI_SYNC", 9)) {   // PG296 (ota.cpp): the WiFi list now, answer in the OTA task
      nbout.println("[UDP] CMD:WIFI_SYNC");
      otaWifiSync();
    }
    if (cmdp && !strncmp(cmdp + 4, "SNIFF=", 6)) {
      bool on = cmdp[10] == '1';
      const char* c = strchr(cmdp + 10, ',');
      uint16_t min = c && c[1] != '*' ? (uint16_t)atoi(c + 1) : 0;
      sniffRequest(on, min);
      nbout.printf("[UDP] CMD:SNIFF=%d,%u\n", on ? 1 : 0, (unsigned)min);
      logNetEvent(on ? "NET CMD_SNIFF_ON" : "NET CMD_SNIFF_OFF");
    }
    if (cmdp && !strncmp(cmdp + 4, "APN=", 4)) {    // APN from the server, tried first (nbapn.h)
      telemetryApnCommand(cmdp + 8);
      logNetEvent("NET CMD_APN");
    }
    if (cmdp && !strncmp(cmdp + 4, "READ=", 5)) {   // one read request into the car (nbread.h)
      uint32_t seq = 0;
      int r = nbReadSubmit(cmdp + 9, &seq);
      char m[64];
      snprintf(m, sizeof(m), "NET CMD_READ #%u %s", (unsigned)seq, r ? "refused" : "accepted");
      nbout.println(m);
      logNetEvent(m);
    }
    // settings from FleetNest (27.10.2026, no WiFi needed): car profile and the sniff file's vehicle tag
    if (cmdp && !strncmp(cmdp + 4, "VEH=", 4)) {
      telemetrySetVehicle(cmdp + 8);
      char m[64];
      snprintf(m, sizeof(m), "CMD %s OK veh=%s", cmdp + 4, carProfile());
      statusLine(m);
    }
    if (cmdp && !strncmp(cmdp + 4, "CAL12V=", 7)) {   // PG285: 12 V calibration from FleetNest
      char m[64];
      telemetryCal12V(cmdp + 11, m, sizeof(m));
      statusLine(m);
    }
    if (cmdp && !strncmp(cmdp + 4, "WEB_PW=", 7)) {  // K13: the password is never echoed into records
      statusLine(webSetPassword(cmdp + 11) ? "CMD WEB_PW OK" : "CMD WEB_PW ERR 8-32 a-z A-Z 0-9 . _ -");
    }
    // PG233: INST=0 (FleetNest FN252, sent once the box is assigned to a car) ends install mode (install.h). Always
    // answered OK, also when it ended before - FleetNest waits for the line and sends the command again otherwise.
#if NB_PROBE
    // CD1 (28.11.2026): PROBE=<bus>[,VW] from FleetNest - the car box is on the modem, the web is out of reach
    if (cmdp && !strncmp(cmdp + 4, "PROBE=", 6) && cmdp[10] >= '1' && cmdp[10] <= '3') {
      extern void probeStart(int bus, bool vw);
      bool vw = !strncmp(cmdp + 11, ",VW", 3);
      probeStart(cmdp[10] - '0', vw);
      char m[48];
      snprintf(m, sizeof(m), "CMD PROBE=%c%s OK (~%s min)", cmdp[10], vw ? ",VW" : "", vw ? "2.5" : "1-2");
      statusLine(m);
    }
#endif
    if (cmdp && !strcmp(cmdp + 4, "INST=0")) {
      instEnd("FleetNest INST=0");
      statusLine("CMD INST=0 OK");
    }
    if (cmdp && (!strcmp(cmdp + 4, "AP=1") || !strcmp(cmdp + 4, "AP=0"))) {   // K12 switch
      webSetApAllowed(cmdp[7] == '1');
      statusLine(cmdp[7] == '1' ? "CMD AP=1 OK" : "CMD AP=0 OK");
    }
    if (cmdp && (!strcmp(cmdp + 4, "WIFI=1") || !strcmp(cmdp + 4, "WIFI=0"))) {   // PG65 (main.cpp wifiRequest)
      bool on = cmdp[9] == '1';
      statusLine(wifiRequest(on) ? (on ? "CMD WIFI=1 OK" : "CMD WIFI=0 OK")
                                 : "CMD WIFI=0 ERR cell off (CELL=0) - WiFi stays on");
    }
    if (cmdp && !strncmp(cmdp + 4, "SNIFF_VEH=", 10)) {
      char m[64];
      snprintf(m, sizeof(m), "CMD %s %s", cmdp + 4, sniffSetVehicle(cmdp + 14) ? "OK" : "ERR");
      statusLine(m);
    }
    // CD23 (2.12.2026, Vojtech "355 áno" / FN355): sleep / ULP tests only in the test build (env v2o_test, NESTBOX_DIAG),
    // GPS_TEST only in the probe build (env v2o_probe, NB_PROBE) - a new box from the factory runs the probe build in a
    // customer car, the sleep tests are bench tests; GPS_TEST is a car test (Vojtech: "GPS_TEST nechaj v probe").
#if NESTBOX_DIAG                                // p60: debug D3 (NAVRH 7) - not in the car build
    if (cmdp && (!strcmp(cmdp + 4, "ULP_READ") || !strcmp(cmdp + 4, "STANDBY?") ||
                 !strncmp(cmdp + 4, "SLEEP_ULP=", 10))) {   // p59: sleep tests from FleetNest (standby.h)
      nbout.printf("[UDP] CMD:%s\n", cmdp + 4);
      standbyRemote(cmdp + 4);
    }
#endif
#if NB_PROBE
    if (cmdp && !strncmp(cmdp + 4, "GPS_TEST=", 9)) {   // p66: GNSS start test from FleetNest (standby.cpp)
      nbout.printf("[UDP] CMD:%s\n", cmdp + 4);
      standbyRemote(cmdp + 4);
    }
#endif
    if (cmdp && !strncmp(cmdp + 4, "SMS", 3)) {      // PG-p8: SMS_ALLOW= / SMS_PIN= / SMS=<number>,<text>
      char m[57];
      telemetrySmsSetting(cmdp + 4, m, sizeof(m));
      statusLine(m);
    }
    if (cmdp && (!strcmp(cmdp + 4, "PART=CD") || !strcmp(cmdp + 4, "PART=0"))) {   // PG177 (part.h)
      bool on = cmdp[9] == 'C';
      char m[56];
      snprintf(m, sizeof(m), "CMD %s %s %s", cmdp + 4, partArm(on) ? "OK" : "ERR nvs", partState());
      statusLine(m);
    }
    if (cmdp && !strncmp(cmdp + 4, "DEBUG=", 6)) {    // PG175: DEBUG=1|0 - the debug log to SD (dbglog.h)
      bool on = cmdp[10] == '1';
      statusLine(dbglogSet(on) ? (on ? "CMD DEBUG=1 OK" : "CMD DEBUG=0 OK") : "CMD DEBUG ERR nvs");
    }
    if (cmdp && !strncmp(cmdp + 4, "LOG=", 4)) {      // PG49: LOG=<file>[,<from byte>] -> HTTPS upload (ota.cpp)
      char* e = nullptr;
      // PG175: LOG=D<boot> / LOG=C<boot> = /DEBUG/D<boot>.LOG / C<boot>.LOG, file id 1000000+ / 2000000+<boot>
      // PG198: LOG=K<boot> = the core dump in flash, file id 3000000+<boot>
      uint32_t base = cmdp[8] == 'D' ? 1000000UL : cmdp[8] == 'C' ? 2000000UL : cmdp[8] == 'K' ? 3000000UL : 0;
      uint32_t f = base + (uint32_t)strtoul(cmdp + 8 + (base ? 1 : 0), &e, 10);
      uint32_t from = (e && *e == ',') ? (uint32_t)strtoul(e + 1, nullptr, 10) : 0;
      // PG256 (15.11.2026, Vojtech "1 2 ano"): the command comes back whole. Why: FleetNest marks a command done only
      // when the line repeats its text (commands.py on_status_lines) - "LOG=1000057,2761942" got "CMD LOG=1000057
      // start", stayed open and was sent again every 60 s (9x, command 550), each time a new upload of the rest.
      char m[64];
      snprintf(m, sizeof(m), "CMD %.40s %s", cmdp + 4, otaLogRequest(f, from) ? "start" : "running");
      statusLine(m);
    }
    if (cmdp && !strncmp(cmdp + 4, "RESEND=", 7)) {
      uint32_t f = (uint32_t)strtoul(cmdp + 11, 0, 10);
      bool started = txqResendRequest(f);
      char m[48];
      snprintf(m, sizeof(m), "NET CMD_RESEND file=%u %s", (unsigned)f, started ? "start" : "running");
      nbout.println(m);
      logNetEvent(m);
      // PG-p14: to FleetNest too (before: SD only - the server never saw the command taken)
      snprintf(m, sizeof(m), "CMD RESEND=%u %s", (unsigned)f, started ? "start" : "running");
      statusLine(m);
    }
    return;
  }
  if (rx->want && eventID == rx->want) {
    strncpy(rx->reply, msg, sizeof(rx->reply) - 1);
    rx->reply[sizeof(rx->reply) - 1] = 0;
    rx->found = true;
    return;
  }
  if (eventID == EVENT_SYNC) feedid = hex2uint16(msg);
}

void udpOnMessage(char* msg, void* ctx)
{
  UdpRx* rx = (UdpRx*)ctx;
  rx->self->onMessage(msg, rx);
}

void TeleClientUDP::inbound()
{
  if (!link) return;
  int len = link->receive(m_rx, sizeof(m_rx) - 1, 10);
  if (len <= 0) return;
  inboundData(m_rx, len);
}

// one received packet; data[len] must be writable. Also for the answer to the PG204 WiFi test packet (netTask):
// the server may put a waiting command into any answer, it must not be thrown away.
void TeleClientUDP::inboundData(char* data, int len)
{
  data[len] = 0;
  dbgout.printf("[UDP] %s\n", data);              // PG270: every answer (ACK) is detail; commands have own lines
  rxBytes += len;
  UdpRx rx;
  rx.self = this;
  rx.want = 0;
  int bad = 0;
  int n = udpSplit(data, len, udpOnMessage, &rx, &bad);
  if (bad) logNetEvent("NET INBOUND_CHECKSUM_MISMATCH");
  if (n) lastSyncTime = millis();
}

void TeleClientUDP::shutdown()
{
  if (login) {
    notify(EVENT_LOGOUT);
    login = false;
  }
  if (link) link->close();
}
