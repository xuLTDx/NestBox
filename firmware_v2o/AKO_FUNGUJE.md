# NestBox_v2O a3 – ako firmvér funguje TERAZ (referencia)

Vojtech 24.11.2026: „Ako nechceš si takéto informácie niekde popísať? Čo ako funguje, kde, … štruktúru fw s funkciami,
odbočkami, podmienkami + čo máme zistené, čo sa rieši.“ Toto je JEDINÝ popis aktuálneho správania (NAVRH.md = história
návrhov, LOGIKA.mmd = stav 18.10., zastaraný). Pri každej zmene firmvéru sa upraví TU, v tom istom commite.
Zdroj: vetva v2o-arduino3, worktree /home/claude/Claude/nestbox_a3, súbory firmware_v2o/nestbox/src/. Riadky = stav 24.11.2026.
Buildy (FleetNest Device.firmware, overené 30.11.2026 14:xx): J0 U9K2M3J0 = Nov 28 2026 14:02:37; kanál v2o_a3 = Nov 28 2026
18:12:59 (a3_20261128_1812_app.bin); **Peugeot VXQH2SY2 = a3 Nov 28 2026 18:12:59 od 30.11. 07:17** (prechod z master
11:51:49, OTA VALID boot 374; nová tabuľka oddielov s coredump od 30.11. 18:26 b379, pozri 3.8).

Súvisiace (čítať pred tvrdením):
- strom firmvéru (úlohy, štart, slučka, verejné funkcie so vstupmi/výstupmi, rozhrania navonok): firmware_v2o/STROM.md (CD22)
- merania (odber, napätia, časy): /home/claude/notes/MERANIA.md
- údaje auta K0 (čo je overené, zdroj, PID): /home/claude/Claude/toyota_sniff/K0_TABULKA.md
- stav projektu, boxy: /home/claude/notes/PROJEKT_STAV.md
- sniffy (všetky, stav): /home/claude/Claude/cardata/SNIFFY.md

## 0. Kde bežím ja, kde NAS, siete, WiFi, USB, zdroj (overené 25.11.2026; Vojtech: „aby si nemal zmätky“)
| čo | kde / adresa | čo z toho vyplýva |
|---|---|---|
| ja (Claude) | server **uLTD**, LAN 192.168.10.22/25 (firma, brána 192.168.10.1), WireGuard wg0 10.74.18.4 | účet claude bez sudo → sudo príkazy pre účet **ultd**; žiadne USB tu nie je |
| OTA server nestbox-ota, FleetNest | ten istý stroj uLTD (192.168.10.22) | box ho vidí cez internet (modem) aj z uLTD_ext priamo |
| **NAS** | doma / stôl, LAN 192.168.0.18/25 (brána 192.168.0.1), wg0 10.74.18.1; `ssh nas` = claudef | trasa 192.168.0.0/24 ide zo servera cez wg0 → server sa dostane na boxy na NTLIRIS (overené: srv → 192.168.0.29 HTTP 401) |
| WiFi **uLTD_ext** | firma, 192.168.10.x, siaha do auta na parkovisku | box v aute → priamo na server (J0 24.11. b25/b26 = 192.168.10.9) |
| WiFi **NTLIRIS** | stôl pri NAS, 192.168.0.x | box len na stole (USB alebo zdroj), do auta nedosiahne; J0 b27 = 192.168.0.29 |
| USB | len na NAS: /dev/ttyUSB0 (CP2102, claudef, dialout) | len prvý flash / zamrznutý box; OTVORENIE PORTU REŠTARTUJE BOX (18.11.) → neotvárať bez dôvodu. ttyUSB0 vznikol 24.11. 15:08 = začiatok J0 b27 (podľa času, port neotváraný) |
| 12 V zdroj | laboratórny zdroj na stole, číta ho len Vojtech (displej) | napätie vidím len z boxu (/api/live, statusy); USB ALEBO zdroj, nikdy oboje; na USB nejde modem/GPS |
| auto | len modem (FleetNest príkazy, statusy, cell OTA); WiFi iba na uLTD_ext na firme | box v aute mimo firmy = žiadne WiFi kroky |

SERIAL CEZ WiFi (bez USB): http://<IP>/api/serial?from=<n> (web.cpp:695 handlerSerial, netlog.cpp netlogRead) = celý
výpis ako na USB (nbout = Serial + kruh); odpoveď „head= from= … next=<n>“, jeden kúsok na volanie → slučka from=next.
Funguje zo servera aj NAS, keď je box na uLTD_ext alebo NTLIRIS; heslo webu cez curl -K - (nikdy nevypisovať).
SD log boxu: /api/log/<n>. USB treba len na prvý flash / zamrznutý box.
Možnosti k boxu: FleetNest DB (st.sh, len čítanie), príkazy cmd.sh (cez modem/WiFi pri ďalšom spojení), web boxu
http://<IP>/api/... (zo servera aj NAS, keď je box na uLTD_ext alebo NTLIRIS), pull-OTA (kanál v2o_a3), USB na NAS.

Build (28.11. CD5, premenované z ovms33): `pio run -e v2o` (bežný do áut), skúšobné `v2o_load/_crash/_fullq/_batt`; výstup `.pio/build/v2o/`.
Postup opravy FW (Vojtech 28.11. „áno“): VOĽNÝ box, na ktorom sa chyba dá testovať (nie box v aute s chybou) -> kanál v2o_test (na ňom najprv stabilný FW, nič nové) -> opravy publikované len na v2o_test, test na voľnom boxe -> overená oprava do stabilného (v2o_a3, zostavený posledný = novší) -> box späť na v2o_a3.
CD23 (2.12., FN355 „355 áno“; predtým CD15): `v2o_probe` = továrenský build novej krabičky = bežný + sonda podľa VIN + PROBE/SCAN + GPS_TEST (NB_PROBE); `v2o_test` = oprava chyby FW + SLEEP_TEST, SLEEP_ULP, ULP_READ, STANDBY?, WDT_TEST, AT= (NB_TEST_BUILD + NESTBOX_DIAG). Prečo: probe build ide do auta zákazníka, testy spánku/watchdogu a AT= sú na stôl. Sniff ostáva aj v stabilnom (CD16).
CD6 (28.11.): bežný `v2o` BEZ ladiacich príkazov (D1–D4, WDT_TEST, GPS_TEST, AT=) a bez PROBE/SCAN; tie sú len v `v2o_test`
(-DNESTBOX_DIAG=1, stôl) a `v2o_probe` (-DNB_PROBE=1, nové auto).
CD1 (v2o_probe): PROBE=<bus>,VW z FleetNest aj webu – 136 adries (0x700–0x77F, odpoveď +0x6A; 0x7E0–0x7E7, odpoveď +8), 22 F187
(číslo dielu), ~2,5 min pri zapaľovaní; každá nájdená jednotka = riadok „PROBE VW <adresa> <číslo dielu>“ / „… nrc=<kód>“, koniec „PROBE VW done bus= found=“. Ladiaci log DEBUG=1/0 ostáva v `v2o`. Pravidlo 17.

## 1. Moduly (súbor → čo robí)

| súbor | čo |
|---|---|
| main.cpp | setup() (poradie štartu), loop(), rozhodovanie o WiFi (wifiSearch/wifiTick) |
| standby.cpp/.h | spánok, prebudenie ULP od 12 V, hlásenie pri státí každé 3 h |
| telemetry.cpp | záznamy (každú 1 s pri motore), motor beží?, čítania UDS (E/U/F riadky profilu), príkazy z FleetNest, modem úloha |
| cardecode.cpp | hodnoty z CAN1 vysielaní (K0 pevne + profil C riadky) |
| profile.cpp/.h | profil auta zo servera (/spiffs/profile.txt): V, M, E, C, U, F, O, B (batéria, FN329) riadky |
| txqueue.cpp | rad na doručenie: záznam sa zahodí až po ACK servera; PSRAM, prežije reštart (nie hlboký spánok -> pred spánkom do LittleFS); /DATA/<n>.ACK; zvyšok z SD (3.1, 3.3) |
| teleclient.cpp | UDP k FleetNest ingest (ACK po uložení) |
| ota.cpp | pull-OTA, WiFi zoznam (places), profil, LOG upload (PG49), stavové riadky (statusLine/otaLog), PG340 sniff upload |
| otaverify.cpp | nový build platí až po prvom prihlásení na server (inak späť) |
| part.cpp | jednorazová zmena tabuľky oddielov (+ coredump 64 KB), sama pri behu motora po potvrdení buildu (3.8) |
| sniff.cpp | sniff 3 zbernice → /SNIFF/S<n>.LOG, minúty v NVS, 60 dní čistenie, PG340 delenie súboru |
| sdwriter.cpp | jediný zapisovač SD (potvrdené zápisy) |
| cellmodem.cpp | SIM7600: CMUX + PPP, GNSS, SMS |
| wifiplaces.cpp | zoznam WiFi miest (poloha, polomer, sieť, heslo) v NVS |
| web.cpp | lokálne API (/api/control, /api/sniff/…, /api/serial, /api/log, /api/ota) |
| errreport.cpp | „ERR <oblasť> <čo>“ / „OK …“ riadky, opakovania x<n> |
| crash.cpp, dbglog.cpp, netlog.cpp, wdt.cpp | pád (RTC + coredump), debug log na SD (DEBUG=1), /api/serial kruh, watchdog |
| clocktrust.cpp | po KAŽDOM štarte (PG362 2.12., predtým len po spánku PG259) sa hodinám neverí, kým ich nenastaví server pri prihlásení / GNSS / NTP; záznamy z tej doby čakajú (max 10 min, TXQ_UNTIMED_HOLD_MS) a pred odoslaním dostanú čas spätne: teraz − (millis teraz − ms značka záznamu), len v tom istom štarte. Riadok „CLOCK <zdroj> after sleep|start ±Ns“ (opravený posun) alebo „CLOCK <zdroj> set“ (hodiny neboli). Prečo: Peugeot 30.11. b374 18 záznamov 2076 (Claude/clock_2076/ROZBOR.md) |
| install.cpp | inštalačný režim (vlastná WiFi NestBox-<ID>, mini stránka) |
| canbus1.cpp, mcp2515.cpp | CAN1 (TWAI), CAN2/CAN3 (MCP2515) – len počúvanie |

## 2. Štart (main.cpp setup, 592)
standbyEarly() (prebudenie zo spánku: overí 12 V, prípadne hneď spí) → PSRAM/netlog → crash/dbglog → SD mount + sdwStart →
CAN1 + sniffInit() (sniff pokračuje, ak mal minúty v NVS) → telemetryBegin() → otaBegin() (úloha ota) → wifiPlacesBegin →
webStart → wdt. loop(): web, can1Tick, readTick, sniffTick, wifiTick, instTick, standbyTick, errTick, čistenie sniffov/debug.

## 3. Hlavné toky s podmienkami

### 3.1 Záznamy a doručenie
- Motor beží (profil M riadok; K0: 0x208 ×0,125 > 0; ďalšie vetvy telemetryEngineOn – v tomto popise ešte NEPREJDENÉ) → záznam každú 1 s (DRIVE_REC_MS, telemetry.cpp:79).
- Každý záznam → SD /DATA/<n>.CSV + rad (txqueue). Zahodí sa až po ACK servera. Identita = (boot, ms od bootu).
- Sieť: WiFi s internetom má prednosť (telemetryWifiForData), inak modem PPP.
- Kedy WiFi „nie“ (build Nov 27 2026 20:53:21, Vojtech 27.11. „1-3 áno“): server cez WiFi mlčí (30 s bez odpovede pri
  čakajúcich paketoch / 2 neúspešné prihlásenia / skúšobný paket každé 2 min) -> box pošle 1 ping na server CEZ MODEM
  (telemetry.cpp wifiServerBad, netlink.cpp nbUdpProbe). Modem odpovie = cesta cez WiFi zlá -> dáta na modem
  („NET wifi-noserver modem-ok inet=<0/1> by <probe|silent|logins>“, potom „ERR NET wifi-nointernet“). Modem tiež mlčí =
  server dole -> ostane na WiFi, dáta čakajú v rade („NET server-silent both inet=… - stays on WiFi“, platí 2 min).
  Riadok len pri zmene výsledku (PG352). Meno servera ešte nezistené -> raz cez DNS modemu (PG354).
  inet = TCP 1.1.1.1/8.8.8.8:53 cez WiFi, len informácia. Prečo: WiFi môže mať internet a blokovať náš server (port,
  captive portal, DNS); 15:49:49 b55 „wifi-nointernet“ na hotspote s internetom. NEOVERENÉ na boxe (ping cez PPP pri WiFi).
- CD7 (build Nov 28 2026 18:12:59): podrobné riadky len pri DEBUG=1 (sériový log + SD /DEBUG/D<boot>.LOG):
  [READ] každé čítanie z auta (zbernica, adresy, otázka, výsledok, odpoveď, ms) | [CAN1] každú minútu rámce/overrun/
  missed/buserr/ticho | [AT] každý AT príkaz modemu s odpoveďou, [CELL] signál pri každom meraní | [GPS] každých 10 s
  NMEA/fix/satelity | [NET] skúšobný paket WiFi, [ACK] čas potvrdenia každého paketu | [STANDBY] pri zmene, čo drží box
  hore (motor, napätie, CAN, OTA, sniff, nový build) alebo „sleep now“ | [WIFI] scan: každá sieť s dBm | [SNIFF-UP] každý POST
  (B, ms, kB/s), [OTA] po 64 KB | [SNIFF] každú minútu rámce/zapísané/stratené.
- PG357 (build po 12:34:31): krok úlohy record / net / loop (od wdtFeed po wdtFeed) > 20 s → „SLOW <úloha> <krok> <s>s“;
  OTA úloha: WiFi zoznam / LOG > 20 s, upload sniffu (1 POST) > 60 s → „SLOW ota <krok> <s>s“ (nie cell, nie sťahovanie buildu).
- Rad (txqueue.h): 1 MB PSRAM (~1 h jazdy po 1 záznam/s), prežije reštart a pád, nie výpadok napájania ani hlboký spánok.
  Plný → najstarší von: so SD kópiou sa neskôr dohrá zo SD, bez nej sa počíta ako stratený (lost=). Bez SD: od 50 % len
  čas/poloha/rýchlosť/smer, od 80 % 1 záznam za 10 s. Záznamy zo státia (SD vyp.) aj do SPIFFS.
- PG223 (commit 8e2036d, 14.11.) poradie posielania: najnovší záznam (keď je v rade nevybavené > 20 s, každých 5 s) ->
  rad, najstarší prvý -> doplnenie zo SD (replay) len na pozadí, keď rad nemá čo poslať, 1 paket naraz. Prečo: Peugeot
  12.11. boot 226-228 replay išiel pred radom -> jazda 1 záznam za ~19 s, server dostával len svoje duplikáty.
- PG223 /DATA/<n>.ACK: čas (ms) každého potvrdeného záznamu, 4 B, len pridávanie, zápis každých 5 s a pred reštartom /
  spánkom (txqAckFlush). Replay potvrdené vynechá („REPLAY acked=<n> not sent again“). RESEND= značky ignoruje.
- Stavové riadky (PID 0x399 = 921): statusLine()/otaLog() – idú v záznamoch, v DB čitateľné cez fn_db/st.sh.

### 3.2 WiFi – kedy hľadá (main.cpp wifiSearch, 207)
- Bez zoznamu miest → nehľadá („nolist“).
- Inštalačný režim / príkaz WIFI=1 (30 min, WIFI_CMD_MS) / 3 min po štarte motora (WIFI_START_MS) → všetky siete.
- Bez polohy → všetky. Inak len siete, ktorých miesto obsahuje polohu („place“), mimo → nehľadá („away“).
- Pri pripojení riadok „WIFI <sieť> IP <ip>“ (len raz pri pripojení, nie priebežne).
- Siete: uLTD_ext (192.168.10.x) = firma, dosiahne do auta; NTLIRIS (192.168.0.x) = stôl (USB/zdroj), do auta nedosiahne.

### 3.3 Spánok (standby.cpp standbyTick ~431)
Zaspí, keď VŠETKO platí: STANDBY_AUTO; 12 V pod 12,8 V nepretržite 10 s (PG148) a nie pod 7 V (stôl); CAN1 ticho 5 min
(STANDBY_QUIET_MS, pri hlásení zo státia 10 s); hlásenie zo státia doručené; nový build nečaká na overenie; SMS o batérii
odoslaná; OTA sťahovanie beží najviac 3 min navyše (STANDBY_OTA_WAIT_MS); PG340: posielanie sniffu najviac 20 min navyše
(STANDBY_SNIFFUP_WAIT_MS); obe čakania začínajú odznova pri každom novom parkovaní (build Nov 28 11:57:24, predtým raz za boot). Pred spánkom: sniff súbor a rad zavreté, modem + WiFi vypnuté.
Batéria (PG260, FN329 1.12. „329 áno“): pri hlásení zo státia (každé 3 h) sa zmeria pokojové napätie pred modemom; pod
„nízka“ → „ERR BATT low“ + SMS majiteľovi, pod „kritická“ → „ERR BATT critical“ + SMS a ďalej len spánok bez hlásení;
rovnaká úroveň znova najskôr o 24 h, po jazde „OK BATT“ a odznova. Hranice pri aute vo FleetNest, prídu s profilom
(riadok B, aj auto bez profilu = len verzia + B, prázdny kód → box ostáva pri VEH); bez B riadku 12,0 / 11,9 V
(standby.h, predtým 12,2: 26.11.–1.12. 8× low pri 12,10–12,20 V). Mimo 10–14 V alebo kritická ≥ nízka → predvolené.
Platí od ďalšieho štartu (RTC, standbyEarly beží pred profileBegin). Riadok „PROFIL … b=nízka/kritická new“.
PG223: PSRAM (rad) sa v hlbokom spánku MAŽE (overené J0 12.11. 22:30 „0 records kept (reserve lost)“; ESP32-WROVER, PSRAM
na VDD_SDIO, ESP-IDF ho v deep sleep vždy vypne, sleep_modes.c:630) -> každý nepotvrdený záznam ide pred spánkom do
vnútornej flash (LittleFS, oddiel „spiffs“, súbor /spiffs/txq_sb.bin cez .new + premenovanie); po zobudení späť do radu
s vlastnou identitou, SD sa nečíta. Riadok po zobudení „TXQ sleep n=<n> <B>B <ms>ms ok|FAILED back=<n>“, po výpadku
napájania „TXQ <n> records back from flash“. Peugeot 30.11. b375/b376: „TXQ sleep n=0 0B … ok back=0“. Hlboký spánok: ULP meria 12 V
každých 200 ms, zobudí pri ≥ 12,8 V; každé 3 h hlásenie zo státia (GNSS max 150 s, 1 záznam, doručenie max 60 s).

### 3.4 OTA, WiFi zoznam, profil (ota.cpp otaTask, slučka každé 2 s)
- Kontrola buildu: každých 6 h (OTA_PERIODIC_MS) alebo OTA_READY / OTA_CHECK. Sťahuje s pokračovaním (Range), flash až pri
  vypnutom motore a ≥ 11,5 V. Nikdy nižšia verzia v rámci jedného druhu buildu.
- Druhy buildu (CD13, Vojtech 1.12. „cd13 áno“; build po 1.12. + nestbox-ota 2.10.0): box posiela variant=NestBox_v2O
  (stabilný, env v2o), NestBox_v2O_probe (v2o_probe), NestBox_v2O_test (v2o_test, NB_TEST_BUILD). Kanál *_probe / *_test
  = ten druh, iný kanál = stabilný. Rovnaký druh → len novší build; iný druh → build kanála aj keď je starší (návrat zo
  sondy na stabilný bez nového vydania); presne ten istý build → nikdy (starý probe build hlási NestBox_v2O, inak by sa
  sťahoval dokola). Prečo: 2Z na probe builde 1.12. by sa na stabilný 28.11. nevrátil. Staré buildy = stabilný.
- CD21 (2.12., FN355, nestbox-ota 2.12.0): to isté pravidlo aj pre OTA_READY – box pri prihlásení posiela VARIANT s druhom
  buildu (teleclient.cpp FIRMWARE_VARIANT = OTA_VARIANT), FleetNest ho drží v Device.variant, watcher ho číta odtiaľ
  a pošle OTA_READY aj pri návrate na starší stabilný build. Prečo: po schválení auta má box
  stabilný build hneď (FN355 bod 7), predtým až pri ďalšom štarte / do 6 h.
- Hlásenie zo státia (build Nov 28 2026 11:57:24, Vojtech 28.11. „3 áno“): hneď po sieti len kontrola buildu + sťahovanie
  (nie WiFi zoznam, LOG, sniff, flash); nie pri nízkej batérii; sťahovanie pokračuje pri ďalšom prebudení (OTAD_OFF, 64 KB).
  Prečo: J0 27.11. 20:54 OTA_READY v státí, do 28.11. 09:31 (5 prebudení) build nestiahol (otaTask čakal 60 s).
- Čakajúci build (STAGED) blokuje posielanie sniffu len keď sa dá hneď flashnúť (motor vyp. + napätie), build 11:57:24.
- PG361 (diagnostika): na konci sťahovania buildu „OTA-PULL CAN1 ov recv=+a flash=+b other=+c“ (príjem / mazanie+zápis flash+NVS / zvyšok), ak pribudol overrun.
- WiFi zoznam + profil: každé 2 h (PLACES_EVERY_S 7200, ota.cpp:277) alebo WIFI_SYNC. Profil platí od ďalšieho štartu.
- LOG=<súbor>[,<od>]: súbor z SD na server po 8 KB s pokračovaním (PG49) – WiFi alebo modem.

### 3.5 Sniff (sniff.cpp)
- SNIFF=1,<min> (max 1440). Minúty v NVS → pokračuje po každom štarte, kým neuplynú. Každý štart = nový /SNIFF/S<n>.LOG.
- Počas sniffu box posiela PID 0x393 (915) = zostávajúce minúty → v DB vidno každý sniff aj bez stiahnutia.
- Build 20:53:21: po KAŽDOM príkaze SNIFF ide 0x393 raz aj bez sniffu (0) → FleetNest potvrdí aj SNIFF=0 na už vypnutý
  sniff. Prečo: cmd 946 27.11. SNIFF=0 o 14:32 po samovypnutí 14:29:14 → poslané 50×, expired.
- Nezačne pri SD ≥ 70 %. Súbory staršie 60 dní (podľa „# clock unix=“) sa mažú.
- PG340 (build Nov 25 2026 00:17:18, na J0 od 25.11. 00:27 b28): CAN1 ticho 60 s a súbor má rámce → súbor sa zavrie („# split“),
  ďalší rámec CAN1 otvorí nový → 1 súbor = 1 jazda.

### 3.6 PG340 posielanie sniffov (build Nov 25 2026 00:17:18, na J0 od 25.11. 00:27 b28)
ota.cpp sniffUpTick (v otaTask): podmienky = WiFi s internetom, OTA token, nebeží OTA sťahovanie ani LOG, sniff práve
nezapisuje. Vyberie najstarší S<n> nad NVS snup/done (rozpracovaný je vždy ten najstarší). Prázdny POST = „čo máš“
(next=), potom POST po 1 MB od next (zo SD po 16 KB). Server nechá všetko, čo prišlo (aj prerušené). Celý → done=n,
„SNIFF-UP S<n> OK <B> <s> s“. Chyba → za 30 s znova sa spýta.
Oprava 27.11. (Vojtech „1 oprav“; build Nov 27 2026 13:42:14 na v2o_a3, spolu s DNS a prázdnym súborom nižšie): rozposlaný súbor drží „posielam“ (spánok čaká) aj keď WiFi chvíľu vypadne
alebo je označená bez internetu, najviac 5 min od posledného pokusu (SNUP_HOLD_MS; mimo WiFi box nečaká); medzi dvoma
súbormi sa „posielam“ nezruší; pri nízkej batérii (s_battLvl) spánok na posielanie nečaká. Prečo: J0 27.11. b46/b47
zaspal 5 min po stíchnutí CAN s S62 na 13 MB zo 79 MB (12:41:20, 12:58:41, „WiFi silent -> back to the modem“).
Prázdny otvorený súbor neblokuje (sniffIdleNow, sniff.cpp): posiela sa, keď nie je otvorený súbor ALEBO CAN1 je ticho ≥ 60 s;
otvorený súbor sa sám nikdy neposiela. Prečo: J0 b50 13:34 po reštarte s tichým CAN S67 s 0 rámcami -> split nikdy -> S62 neodišiel.
DNS: mená cez lwip_getaddrinfo (netlink.cpp lwipResolve), TLS connect(ip, port, host) - nie Arduino hostByName (PANIC b48, 6a). Nová SD karta (nižšie čísla) → done=0.
Počítadlá CAN1 (overrun/missed/buserr) = súčet za boot, reštart ovládača (READ, hľadanie rýchlosti) ich už nenuluje (PG355, canbus1.cpp stop()).
Diagnostika (build 20:53:21, dočasná): „SNIFF-UP S<n> CAN1 ov sd=+a wifi=+b other=+c @<off>“ po každom POST s prírastkom
CAN1 overrun (SD čítanie / WiFi zápis / zvyšok). Prečo: 27.11. overrun x54/x52/x13 presne v oknách uploadu (can_overrun/ROZBOR.md).
Počas jazdy sa neposiela (build Nov 28 2026 12:05:02, Vojtech 28.11. „sprav to takto“): jazda = rýchlosť > 5 km/h z CAN (0x38D, čerstvá 5 s), inak z GPS (fix do 10 s) – telemetry.cpp telemetryDriving. Bežiaci motor na mieste neblokuje (na firme stojí, WiFi silná). Rozbehnutý POST (≤ 1 MB) dobehne. Prečo: upload ide s CAN1 overrun (27.11.).
Server nestbox-ota 2.8.0 (/home/claude/GitHub/NestBox-OTA ota_server.py _sniff_post): /home/nestbox-ota/sniffs/
<box>_S<n>_<veľkosť>.LOG (.part/ rozpracované) → systemd path unit claude cardata-sniff.path → cardata/receive.py.

### 3.7 PG358 ochrana proti slučke pádov (crashloop.cpp/.h, Vojtech 28.11. „358 áno“)
- 5 reštartov pádom (PANIC, TASK_WDT, INT_WDT, WDT, vlastný watchdog) za 10 min = slučka (počíta RTC pamäť, nie POWERON).
- Prvá slučka: návrat na druhú partíciu, ak má build označený „dobrý“ (24 h po OTA VALID bez slučky, NVS CL_GOOD) a sha
  padajúceho buildu je známe (z OTA) → sha do OTAV_REJ (OTA ho znova neinštaluje, kým nepríde novší).
  Riadok „CRASHLOOP rollback sha=… -> <partícia> <dátum> <čas>“. Sťahovanie do partície s dobrým buildom značku zmaže.
- Inak vypne jednu časť na 30 min / 2 h / 6 h: modem (pád v cell/CMUX/PPP; len kým WiFi nesie dáta), WiFi (krok WIFI…),
  inak sniff + čítania z auta. Nikdy obe siete. Záznamy na SD stále. „CRASHLOOP n=5 10min last=<úloha>/<krok> -> <časť> off <min>min“,
  na konci „CRASHLOOP <časť> on again“. Úroveň sa vynuluje po 24 h bez slučky.
- 2 pády za 10 min alebo vypnutá časť → OTA kontrola hneď po sieti (nie po 60 s), „OTA-PULL CHECK crash loop“.
- Obmedzenie: pád ešte pred crashLoopBegin (setup pred otaBegin) sa nezaráta. Build označený dobrý: „CRASHLOOP build marked good (24 h)“.

### 3.8 Zmena tabuľky oddielov (part.cpp/.h, PG177 12.11. + PG300/PG303 23.11., commit 7e91982)
- Cieľ: + oddiel „coredump“ 64 KB na 0xFF0000 (výpis pádu, crash.cpp PG198), „spiffs“ o 64 KB menší; nvs, otadata,
  app0, app1 bajt po bajte rovnaké. Zavádzač ani OTA tabuľku nemenia – robí to tento firmvér jedným zápisom sektora 0x8000.
- SAMO (PG300), bez príkazu: keď (1) tabuľka vo flash je presne známa stará (part.cpp TABLES), (2) build je potvrdený
  (OTA VALID), (3) 12 V ≥ 13,0 V nepretržite 30 s (PART_MIN_V/PART_STABLE_MS = beží motor; nikdy na USB), (4) v rade
  najviac 5 záznamov, (5) nebeží OTA. Prečo motor: 12.11. dohoda „auto naštartované na jeden update“ – výpadok napájania
  počas zápisu (desiatky ms) = box nenaštartuje. NAHRATIE firmvéru je naopak len pri VYPNUTOM motore (flashAllowed),
  preto sa tabuľka nemení v tom istom momente ako OTA, ale pri najbližšom behu motora po potvrdení.
- Zápis: ESP-IDF zápis do tabuľky zakazuje (DANGEROUS_WRITE_ABORTS) -> na jeden sektor dočasná kópia os_func s
  region_protected len pre 0x8000; prečítanie späť, pri rozdiele zapíše starú („PART ERR verify … old restored“).
- Riadky: „PART <cieľ> written“ -> reštart -> „FS <K> > part <K> - erased OK“ (LittleFS väčší než nový oddiel sa raz
  vymaže, PG303 – bez toho nekonečný reštart, 2Z 23.11. 12:32) -> „PART OK <cieľ> coredump 64K @ff0000 spiffs 8064K“.
- PART=CD zapne aj na USB (stôl), PART=0 vypne natrvalo pre tento cieľ, PART? stav. Po pokuse / chybe ten istý build
  neopakuje, novší build skúsi raz.
- Overené: J0 23.11. 13:18:56 (motor 924 ot., 15,42 V) „PART v2o_cd written“, 13:20 „PART OK“. Peugeot VXQH2SY2: 30.11.
  18:26:34 b378 „PART v2o_cd written - restart“, 18:26:40 b379 „FS 8128K > part 8064K - erased OK“, 18:26:41 „PART OK
  v2o_cd coredump 64K @ff0000 spiffs 8064K“ (sám pri prvom behu motora po OTA, bez príkazu).

### 3.9 CD13 / FN308 probe podľa VIN (len env v2o_probe, telemetry.cpp „probe by VIN“ + ota.cpp probeTick; Vojtech 1.12. „1 ano“)
- Štart motora -> 5 s VIN (OBD 09 02, PG233) -> HNEĎ GET OTA server `probe.txt?vin=<VIN>` (proxy na FleetNest GET
  /api/ota/zariadenie/<id>/probe/?vin=) -> riadky `V\t<verzia>` + `Q\t<bus>\t<tx>\t<rx>\t<požiadavka>` (len čítacie služby, max 512).
  Prázdna verzia / chyba siete -> znova o 60 s, kým beží motor, max 10× („PROBE list empty|ERR after 10 tries“).
  Poistka: ten istý GET s WiFi zoznamom každé 2 h. Prečo ?vin=: nový box sa prihlási skôr, ako VIN prečíta.
  Prvý GET najskôr ~60 s po štarte boxu (otaTask čaká na sieť a hodiny).
- Verzia už hotová (NVS PRB_DONE) = nič. Inak „PROBE list v= n= bad=“, pri bežiacom motore „PROBE start“, otázky po jednej
  (1 s bez odpovede). Motor vyp. = „PROBE stopped engine off i/n“, pri ďalšom štarte znova od prvej (žiadny polovičný výsledok).
- Výsledok (PSRAM): riadok na otázku `<bus> <tx> <rx> <požiadavka> ok|nrc=<hex>|none|err=<výsledok nbread> <ms> <odpoveď hex>`
  + `PROBE done v=<verzia> found=<počet ok>` (aj stavový riadok). POST `probe?v=<verzia>` na OTA server (kópia
  /home/nestbox-ota/probes/<box>_<verzia>.txt, ďalej FleetNest POST probe/<verzia>/); 200 len keď FleetNest prijal,
  inak box znova o 60 s („PROBE send ERR http=“). Po 200 „PROBE sent v=“ + PRB_DONE. Hlboký spánok / výpadok pred
  odoslaním = výsledok stratený, probe beží znova.
- OTA server nestbox-ota 2.9.0+ (repo NestBox-OTA).
- Overené 2.12.2026 2Z (U9K2652Z) v Caddy, probe build Dec  1 2026 14:24:21, b1059, motor beží: auto s profilom 2K -> FleetNest
  vracal prázdny zoznam (FN314-3, chýbala žiadosť FN328) -> 14:27:04 „PROBE list empty after 10 tries“; po žiadosti
  (FleetNest) + WIFI_SYNC: 14:27:35 CMD WIFI_SYNC OK, :36 „PROBE list v=d81ec06b7c71 n=1“, :37 start, :38 done found=1,
  :39 sent; odpoveď 0x715->0x77F (airbag) 22F187 ok 77 ms = 62 F187 „2K5959655“ (diel airbagu 2K) = platforma 2K;
  FleetNest fleet_proberun zapísaný, probe_requested_at zrušený. Nedostatok: prázdny zoznam box 10 min nehlási.

## 4. Príkazy (FleetNest commands / web /api/control)
SNIFF=1[,min] | SNIFF=0 | SNIFF? | SNIFF_BUSES= | SNIFF_LIMIT= | SNIFF_PURGE | SNIFF_VEH= ; OTA_READY | OTA_CHECK | OTA? |
OTA_TOKEN= | OTA_HOST= | OTA_PORT= ; WIFI_SYNC | WIFI=1/0 ; LOG=<n|D<boot>|C<boot>>[,od] ; DEBUG=1/0 | DEBUG? ;
READ= | PROBE= | SCAN= | CAR? | TEL? | VEH= | REC_S= ; STANDBY? | SLEEP_TEST= | SLEEP_ULP= | ULP_READ ; CELL= | CELL_APN= |
AT= | SMS… ; SDW? | PART? | RESTART | INST=0.
Zaradiť príkaz: /home/claude/Claude/fn_db/cmd.sh <box> '<príkaz>'.

## 5. Čo máme zistené (odkazy, nie kópie)
- Údaje K0 zo zbernice / čítania: K0_TABULKA.md (overené, kandidáti, vyradené).
- Odber: prevádzka 0,1–0,17 A; spánok na 12 V 0,017–0,020 A = 17–20 mA (Vojtech 25.11.; MERANIA.md).
- Sťahovanie sniffu cez WiFi z boxu: ~170 kB/s (fetch.py 24.11., J0 na NTLIRIS).
- J0 v Toyote na firme (27.11.): uLTD_ext len −81 až −88 dBm, box ho pod prahom preskakuje („-skip“), pripojí pri −86;
  posielanie sniffu 46 kB/s, keď ide (12:38–12:41), potom TLS na ultd.mooo.com:6001 zlyhá po 32 s; UDP prihlásenie ide.
  Bližšie parkovať ani ďalší AP NEDÁ (Vojtech 27.11. „Nie nedá“) -> s týmto signálom treba počítať.
- K0: CAN1 (OBD 6/14) po vypnutí motora beží naplno (~900–3600 rámcov/s), kým auto nie je zamknuté; ticho až po zamknutí
  (riešené skôr v chate: Peugeot motor vyp. 11:20:58, zamknuté, CAN ticho od 11:24:15; Vojtech 27.11. „to už sme riešili“).
  ROZPOR 27.11.: J0 v Toyote, motor vyp. ~12:36:40, auto NEzamknuté (Vojtech) -> SNIFF-UP S62 start 12:38:13, t. j. CAN1 ticho
  60 s už ~30 s po vypnutí motora bez zamknutia. Staršie sniffy J0 S30/S38/S42: posledný rámec CAN1 64-113 s po otáčkach 0.
  Kedy K0 CAN1 stíchne (motor vyp. / zamknutie / čas) NEOVERENÉ - overiť z S62 (# split, posledné rámce) - Peugeot vs Toyota?

## 6. Čo ešte box / FleetNest NEROBÍ alebo robí len čiastočne (stav 25.11.; zdroj K0_TABULKA.md)
| čo | dnes | čo chýba |
|---|---|---|
| AdBlue | len čítaním CMM D558/D517/D513 → 0x3A2/0x3A6 | mierka NEOVERENÁ (treba doliatie so známym L); na zbernici nenájdené |
| značka z kamery | 0x5F2 b2 → 0x3B1 v profile | PG304 otvorený: príznaky b3 00/C0 nevysvetlené; „50“ 24.11. 14:15:01 v dátach nenájdená |
| výsledný limit | FleetNest logika D (24/31 hlásení) | PG327 – lepšia logika kamera + mapa |
| prekročenie rýchlosti | – | počíta FleetNest z limitu, závisí od PG327 |
| tankovanie | FleetNest zo skoku 0x54E / D8C4 | priamy signál nenájdený (0x432 vyradené) |
| palivo litre, spolujazdec, servis, olej | len čítaním (UDS) | na zbernici nenájdené (spolujazdec najlepšie 92 %) |
| motor beží – všetky vetvy | profil M + K0 0x208 | popis vetiev telemetryEngineOn v tomto dokumente chýba |
| CAN1 overrun (prebehy) | PG308 nasadené (LASTPOS max 5 min za jazdy) – opakovaní menej, nezmizlo | ďalší podozriví: TXQ_CUR NVS každých 30 s, TWAI ISR mimo IRAM; overiť jazdou na builde 25.11. (riadok 6a) |
| CAN3 | – | PG317 LS.CAR (zásah do káblov) |

## 6a. Čo sa riešilo a čo je vyriešené (dátum, dôkaz; zatvára len Vojtech)
| vec | čo sa spravilo | výsledok (overené) | stav |
|---|---|---|---|
| Prechod Peugeot master -> a3 (generálka PG287-PG294) | 23.11.: J0 = 1:1 Peugeot (erase + USB: starý zavádzač Arduino 2.0.14, stará tabuľka, master 12.11. 11:51:49), potom ako Peugeot: crash build -> návrat cez STARÝ zavádzač, a3 cez OTA v aute, nová tabuľka (PART v2o_cd), profil K0. Claude/peugeot_generalka/PLAN.md | 10:32 OTA ROLLBACK crash-or-reset; 12:19:34 OTA VALID a3; 13:20 PART OK + FS erased OK + PROFIL K0, bez pádu | overené; Peugeot prepnutie = PG305 (28.11. žiadosť FleetNest) |
| CAN1 overrun PG307/PG308 | 23.11.: rozbor Claude/can_overrun/ROZBOR.md – HW RX FIFO TWAI (~5 rámcov) sa plní, keď je cache vypnutá pri zápise do flash (ISR nie je v IRAM); najviac pri OTA zápise (+211, +187). PG308 (5714041, build 23.11. 14:43:42): LASTPOS do NVS max raz za 5 min za jazdy (predtým každých 50 m). Na J0 od 24.11. 09:19 (b22). | DB 0x399: pred PG308 po štarte +14..+29, potom x1–x4 / 10 min; po PG308 (b24–b26) po štarte +23..+30, potom x1 / 10 min; počas OTA x22; missed +144 raz (b25). Menej, nezmizlo. | čiastočne – otvorené PG308 |
| PG340 sniffy posiela box sám | firmvér 430a503 (build Nov 25 2026 00:17:18), nestbox-ota 2.8.0 d85c0ee, cardata receive.py (oprava „už máme“ 25.11.), sniffy.py (párovanie b73) | 25.11. 12:05–12:09 J0 poslal 32 chýbajúcich sniffov, 14:29–14:30 2Z S1–S10; všetky na serveri, u mňa, na NAS; na J0 aj 2Z SD nič neposlané neostalo | funguje na malých súboroch; veľký súbor z jazdy NEOVERENÝ |
| PANIC lwIP DNS/SNTP (PG263 a znova 27.11.) | 16.11. PG263: dns_setserver len pod LOCK_TCPIP_CORE (J0 b85, úloha net) | 27.11. 13:03–13:04 J0 b48 (build Nov 25 00:17:18, Toyota na firme, hneď po pripojení uLTD_ext pri slabom signále): ERR SYS panic IllegalInstruction ota, bt = __assert_func <- sys_untimeout <- sntp_retry <- sntp_dns_found <- dns_call_found <- dns_clear_cache (ten istý reťazec ako b85, ale úloha ota); COREDUMP 36068 + crash log C48 na SD boxu | OTVORENÉ – PRÍČINA NÁJDENÁ (coredump K48, gdb): Arduino 3.3.11 NetworkManager::hostByName (libraries/Network/src/NetworkManager.cpp:84) volá dns_clear_cache() BEZ zámku jadra lwIP, keď sa zmení „má IPv4 / IPv6“ (pripojenie / výpadok WiFi alebo PPP); ak práve čaká DNS dopyt SNTP, jeho callback -> sntp_retry -> sys_untimeout -> assert „Required to lock TCPIP core“. Volané z ota.cpp:844 sniffUpPost -> WifiConn::connect (ota.cpp:202) -> NetworkClientSecure::connect(host). Spoločná príčina s b85 (16.11.): dns_clear_cache bez zámku pri čakajúcom SNTP; PG263 opravil len naše volania. Ďalšie cesty cez hostByName: netlink.cpp:72 nbResolve, telemetry.cpp:921-922. Napätie nie (C48: bez štartu, 12 V OK; ENGINE START až v b49). Návrh opravy čaká na Vojtecha. |
| FN310-3 READ ESP číslo dielu Peugeot neúplné | 30.11. 18:31:10 Peugeot VXQH2SY2 b379 (a3 Nov 28 18:12:59, jazda), príkaz 1091 READ=1,6AD,68D,22F0FE (6AD/68D = ESP): výsledok 5 = NBR_CF_TIMEOUT (nbread.h:154), dáta „62 F0 FE 00 00 00“ = len prvý rámec. Rozbor (nbread.h:144-155, canbus1.cpp:175-218): prvý rámec s naším DID prišiel -> zbernica a adresy správne; flow control 30 00 00 odoslaný (single-shot, OK = zaradený, nie potvrdený na zbernici); potom 1 s žiadny rámec z 68D (pri strate len časti by bol 6 CF_ORDER). Ten istý kód prečítal na J0 16.11. celú odpoveď (973928). V boote CAN1 overrun (+56 18:27:51, x1 do 18:37:51). | príčina NEZNÁMA: ESP ďalšie rámce neposlal, alebo ich box nevidel | ODLOŽENÉ (Vojtech 30.11.: Peugeot vo Švédsku, sniff sa nedá stiahnuť) – po návrate: SNIFF na Peugeot + počas jazdy ten istý READ, sniff ukáže rámce z 68D. FleetNest docs/odlozene.md FN310-3. |

## 7. Plán (poradie podľa dohody; uzatvára len Vojtech)
1. PG340: inštalácia nestbox-ota 2.8.0 (sudo ultd) → príjem sniffov na serveri (cardata-sniff.path, seed) → OTA J0 (PG342, vlastné áno) → prvý príchod na uLTD_ext overí posielanie.
2. Spoločné vyhodnotenie sniffov (aj jazdy 20. a 21.11.) – evaluate.py len spolu.
3. PG305: 26.11. otázka prepnúť Peugeot na v2o_a3.
4. AdBlue mierka pri najbližšom doliatí so známym množstvom.
5. PG304 / PG327 značky a limit z vyhodnotenia sniffov.
7. U9K2652Z (2Z): Vojtech 25.11.: v poriadku, že má build v2o_a3 (vlastný profil), na 2Z sa ešte bude robiť diag a sniff. 25.11. 14:27 zapnutý na zdroji (NTLIRIS 192.168.0.33), 14:28 OTA na build Nov 25 2026 00:17:18 (VALID 14:28:54, b1048), 14:29-14:30 poslal S1-S10 (najväčší S7 688525 B za 5 s), na boxe mu nič neostalo. J0 od 25.11. 14:28 v Toyote (b30, cell online). Plán (Vojtech 26.11. „zajtra asi“): 2Z do Caddy 27.11. - jazda + SNIFF (zapnem cmd.sh, keď napíše že jazdí); overiť čítanie profilu 2K, DID 1018 za jazdy, READ 02BD; Launch dvere + motor podľa odpovede (2K_TABULKA.md).
6. Z PROJEKT_STAV.md 6 (otvorené dlhšie): PG222 mazanie potvrdených /DATA pri plnej SD, box bez SIM, šifrovanie flash/NVS, ACK test v aute, CELL REG LOST v aute, OTA cez cell v aute.
