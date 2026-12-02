# NestBox_v2O a3 – strom firmvéru: kto koho volá, čo dostane, čo vráti

CD22 / FleetNest FN354 (Vojtech 2.12.2026: „system aj fw … modulárny, z hlavného stromu programu sa volajú funkcie,
špecifický zdokumentovaný formát, funkcia (modul) vracia odpoveď tiež podľa zdokumentovaného formátu … obaja musíte
mať komplet prehľad“; „354 áno“ vo FleetNest). Pár k FleetNest docs/strom-kodu.md. Spoločné formáty box ↔ OTA server ↔
FleetNest sú v FleetNest docs/komunikacia.md (sekcia Rozhrania); tu je strana boxu so zdrojom (súbor:riadok).
Ako sa správa = AKO_FUNGUJE.md; tento súbor = štruktúra a formáty. Pri pridaní / zmene verejnej funkcie sa upraví tu
v tom istom commite. Zdroj: vetva v2o-arduino3, firmware_v2o/nestbox/src, stav 2.12.2026 (commit 835c467).

## 1. Úlohy (FreeRTOS tasky) – kto beží súbežne
- loop (Arduino, jadro 1) – main.cpp loop(), strážený watchdogom WDT_LOOP
- record (telemetry.cpp:1733, jadro 1) – záznam každú 1 s pri motore → txqPush + SD
- net (telemetry.cpp:1734) – UDP na FleetNest: prihlásenie, pakety z txqNextPacket, ACK, príkazy
- cell (telemetry.cpp:1735) – modem: PPP, CSQ, GNSS, SMS
- ota (ota.cpp:1194) – každé 2 s: build, WiFi zoznam, profil, sonda (len probe build), LOG/sniff upload, stavové riadky
- can1rx (canbus1.cpp:112, jadro 0), can2rx / can3rx (mcp2515.cpp:147, jadro 0) – príjem CAN rámcov
- cmux (cellmodem.cpp:38) – čítanie CMUX kanálov modemu
- sdwriter (sdwriter.cpp:385) – jediný zapisovač SD karty
- dbglog (dbglog.cpp:112) – debug log na SD (len DEBUG=1)
- sniffload / sniffchk (sniff.cpp:434/815) – len lavicové buildy (TEST_SNIFF_LOAD, SNIFF_CHECK)

## 2. Štart – main.cpp setup() (599), poradie je podstatné
telemetryEarly (rezerva PSRAM radu) → clockTrustBegin → standbyEarly (prebudenie zo spánku: potvrdí alebo znova
zaspí, nevráti sa) → netlogBegin → tlsMemToPsram → wdtBegin → crashBegin → spiBusBegin → mx7317Begin + CAN1 vysielač
vyp. → sdwStart → can1Begin → sniffInit → telemetryBegin(bootId, sdOk) (NVS, úlohy record/net/cell) → wdtReportLast →
crashReportLast → partBootReport → crashCoreDumpReport → dbglogBegin → wifiPlacesBegin → instBegin → otaBegin →
crashLoopBegin → telemetrySmsCfgReport → statusLine(BOOT …) → wifiTick → webStart → wdtRegister(WDT_LOOP).
Profil: profileBegin sa volá z telemetryEarly po súborovom systéme (profile.h:84).

## 3. Hlavná slučka – main.cpp loop() (676)
wdtFeed → crashLoopTick → webProcess(20) → can1Tick → readTick (READ príkaz) → sniffTick → wifiTick → instTick →
standbyTick → errTick → partTick → raz za hodinu sniffPurgeOld + dbglogPurge (len keď sú hodiny nastavené).

## 4. Moduly – verejné funkcie (vstup → výstup); zdroj = hlavička .h
Formát: `funkcia(vstup) → výstup` – kto volá.

### Záznamy a doručenie
- txqueue.h – rad na doručenie (záznam sa zmaže až po ACK servera)
  - txqPush(ts, rec, len) → bool prijatý – record
  - txqNextPacket(out, cap, devid) → dĺžka paketu, 0 = nič – net; paket = `<devid>#<PID_TX_BOOT>:<boot>,<PID_TX_PACKET>:<č.>…*<CS>` (txqueue.cpp:680)
  - txqOnAck(packetNo) – net po ACK; txqSendFailed() – net
  - txqSleepSave() – pred spánkom do flash; txqAckFlush(force) – /DATA/<n>.ACK
  - txqResendRequest(fileId) → bool – príkaz RESEND=; txqStatus(buf,size) – web
- store.h – text záznamu: pole `<pid hex>:<hodnota>`, paket `<devid>#…*<checksum>`; SD kópia `<pid>,<hodnota>` riadky + `FE,<text>`
  - CStorage::log(pid, hodnoty[], počet) – record; DataLog::logEvent(text) – udalosť na SD
- teleclient.h – UDP správy zo servera
  - udpOnMessage(msg, ctx) – net; správa = `<telo>*<CS>` (udpmsg.h: CS = 8-bitový súčet tela, 2 hex)
  - príkazy FleetNest prichádzajú ako telo s `CMD:` (teleclient.cpp:271); zoznam AKO_FUNGUJE.md 4
- clocktrust.h – čas
  - clockTrusted() → bool; clockSetFrom(t, zdroj) – prihlásenie / GNSS / NTP; clockTakeLine(out,cap) → bool riadok „CLOCK …“

### Auto
- canbus1.h – CAN1 (TWAI), len počúvanie
  - can1Begin(), can1Tick() – loop; can1Stats() → Can1Stats{running,kbit,frames,lastFrameMs,rxMissed,rxOverrun,busErr}
  - can1SetSniffHook(fn) – sniff; can1Exchange(NbRead*, resp, cap, *respLen, *nrc) → NbReadResult – READ
- cardecode.h – hodnoty z CAN1 vysielaní
  - carSetProfile("K0"|""), carValues() → CarValues – record; carFromRead(txId, resp, len) – výsledok čítania; carFromObd(rpm, km/h)
- profile.h – profil auta (/spiffs/profile.txt), formát riadkov V/M/E/C/U/O/B/F = profile.h:7-23 (aj kap. 5)
  - profileStore(telo, *changed, summary, cap) → bool – ota; profileGet() → Profile* alebo nullptr – record, cardecode
  - profileStoredVer() → verzia ("" žiadna) – ota; profileCanFrame(bus,id,dlc,d) – CAN1; profileCanValue(i, *ProfVal) → bool – record
- sniff.h – sniff 3 zberníc na SD
  - sniffRequest(on, minúty) – príkaz SNIFF; sniffTick() → udalosť – loop; sniffFill(buf,cap,*frames,*last) → bajty – sdwriter
  - busExchange(NbRead*, …) – READ na CAN2/3; sniffStatus / sniffLive – web
- telemetry.cpp (bez hlavičky; extern funkcie) – record/net/cell úlohy, VIN, čítania UDS podľa profilu, sonda podľa VIN
  (len NB_PROBE: probePlVinRead, plTick, vinTick, scanAutoTick – telemetry.cpp:2117, 2303). Vnútorné funkcie zatiaľ
  NEPOPÍSANÉ tu – doplniť (najväčší súbor).

### Spojenie
- cellmodem.h – SIM7600: CMUX + PPP, GNSS (GnssFix), SMS. Verejné metódy triedy CellLink zatiaľ NEPOPÍSANÉ tu.
- netlink.h – nbResolve(host, ip) → bool (DNS s cache), nbResolveNow, nbUdpProbe(…) → bajty odpovede
- wifiplaces.h – WiFi miesta z FleetNest
  - wifiPlacesStore(telo, *changed, *total, *usable) → bool – ota; wifiPlacesCount() → počet (0 = WiFi sa nehľadá)
  - wifiPlaceGet(i, *WifiPlace) → bool; wifiPlaceHolds(miesto, lat, lng) → bool – main wifiTick
- ota.h – OTA server (kap. 5)
  - otaBegin(); otaRequest() – OTA_READY; otaWifiSync() – WIFI_SYNC; otaBusy() → bool – standby čaká
  - statusLine(text) – stavový riadok do FleetNest (PID 0x399); otaTakeStatus(out,cap) → bajty – record
  - otaSet(kľúč, hodnota) → bool – OTA_TOKEN/HOST/PORT; otaLogRequest(súbor, od) → bool – LOG=
- otaverify.h – nový build platí po prvom prihlásení
  - otaVerifyLoggedIn() – telemetry; otaVerifyPending() → bool; otaVerifyFlashed(sha); otaVerifyRejected(sha) → bool

### Spánok a napájanie
- standby.h
  - standbyEarly() – prvé v setup; standbyTick() – loop; standbyParkedBoot() → bool; standbyWakeName() → "-"|"VOLTAGE"|"REPORT"|"TEST"
  - standbyBattLimits(low, crit) – profil B riadok; standbyBattPending(sms, cap, devid) → úroveň 0/1/2 + text SMS
  - len NESTBOX_DIAG: standbyTest(s, ulp), standbyUlpRead(buf,cap), standbyRemote(cmd)

### SD karta
- sdwriter.h – jediný zapisovač: sdwDataOpen/Write/Mark/Sync/Close, sdwSniffOpen/Close, sdwStatus, sdwDataDead() → bool
- store.h – sdLock()/sdUnlock() (rekurzívny zámok SD pre všetkých)

### Ochrana, chyby, log
- wdt.h – wdtRegister(úloha, limit ms), wdtFeed(úloha, krok), wdtReportLast(), wdtTest(co) (len NESTBOX_DIAG cez web)
- crash.h – crashBegin, crashReportLast, crashCoreDumpReport, crashCoreDumpSent
- crashloop.h – crashLoopBegin(predch. krok), crashLoopTick, crashLoopEarlyOta/CellOff/SniffOff → bool, crashLoopValid(sha)
- errreport.h – errReport(oblasť, čo, detail) → riadok „ERR <oblasť> <čo>“; errOk(…) → „OK …“; errTick – loop
- netlog.h – netlogLine(text), netlogRead(od, out, cap) – /api/serial
- dbglog.h – dbglogSet(on) → bool (DEBUG=1/0), dbgLine(text)
- part.h – partArm(on), partState() → "old"|"new"|"unknown", partTick, partBootReport
- install.h – instBegin, instActive() → bool, instTick, instEnd(prečo)

### Hardvér
- spibus.h spiXfer; max7317.h mx7317Out(port, level); mcp2515.h CAN2/3 (CanRx, McpStats); hw.h piny

## 5. Rozhrania boxu navonok (strana boxu; spoločný popis = FleetNest docs/komunikacia.md)
### Box → FleetNest (UDP ingest)
- paket `<devid>#<PID_TX_BOOT hex>:<boot>,<PID_TX_PACKET hex>:<číslo>,<pid hex>:<hodnota>,…*<CS>` (store.h, txqueue.cpp:680)
- PID čísla: telemetry.cpp:46-75, store.h:13-26 (spoločné s FleetNest apps/telemetry/pids.py); stavové riadky = PID 0x399
- odpoveď servera `<telo>*<CS>`, ACK + príkazy `CMD:<príkaz>` (udpmsg.h, teleclient.cpp)
### Box ↔ OTA server (HTTPS, /api/nestbox/ota/<token>/…; ota.cpp)
- meta.json?build=<build>&variant=NestBox_v2O[_probe|_test] → `{"available": false}` alebo
  `{"available": true, "size": <bajty>, "sha256": "<64 hex>"}` (NestBox-OTA ota_server.py:312-346; box číta ota.cpp:550-562);
  firmware.bin (596, Range)
- ota_confirm?size=&sha256= (676); diag?l=<riadok> (724)
- profile.txt → riadky V/M/E/C/U/O/B/F (ota.cpp:340, formát profile.h:7-23)
- wifi.txt → jedna sieť na riadok, TAB: `<lat>\t<lon>\t<polomer m>\t<názov>\t<heslo>`; polomer 0 = sieť bez adresy
  (hotspot mobilu) (ota.cpp:372, wifiplaces.h:9-12). Heslá sa nikde nevypisujú.
- probe.txt?vin=<VIN> → `V\t<verzia>` + `Q\t<bus>\t<tx hex>\t<rx hex>\t<požiadavka hex>` (ota.cpp:426; len probe build)
- POST probe?v=<verzia> → riadky `<bus> <tx> <rx> <req> ok|nrc=|none|err= <ms> <hex>` + `PROBE done v= found=` (ota.cpp:448)
- POST log?file=&off=&size= (865) – súbor /DATA/<n>.CSV, /DEBUG/D<n>.LOG, /DEBUG/C<n>.LOG
- POST sniff?file=&off=&size= (954) – /SNIFF/S<n>.LOG

## 6. Čo tu ešte chýba (doplniť)
1) vnútorné funkcie telemetry.cpp (record/net/cell, READ, VIN, sonda) so vstupmi a výstupmi;
2) metódy CellLink (cellmodem.h).
