// PG259 (16.11.2026, Vojtech "259 teraz"): is the system clock good enough for a record's time?
// Why: the RTC runs about 2-3 % fast in deep sleep. J0 16.11.: after 90 min of sleep the first 5 status lines
// carried 09:21:25-29 local, the server got them at 09:18:56 (149 s in the future); in the night 109-198 s after
// each 3 h report sleep. The clock looked valid (> 2025), so the records were stamped with it. After a weekend in a
// car it would be about an hour (computed, NEOVERENE). Now, after a deep-sleep wake, the clock is not trusted until
// the server login (TM=), GNSS or NTP sets it; records made meanwhile wait without a time and get it computed
// back from their ms stamp (txqueue.cpp untimedAction, the same path as a power-on without a clock).
// PG362 (2.12.2026, Vojtech "362 áno"): the same after EVERY start, not only a deep-sleep wake. Why: Peugeot 30.11.
// 07:17 boot 374 (first a3 start after the OTA from master) stamped 18 records 2076-04-26 for 26 s until the server
// login - after a restart the clock was trusted when > 2025. The clock that survives a reset is boot time (RTC STORE2/3)
// + the RTC counter kept in RTC memory; IDF 5.5 zeroes that counter when its checksum fails (another firmware / OTA,
// esp_clk.c:107-118), IDF 4.4 (master) kept it without a checksum - analysis /home/claude/Claude/clock_2076/ROZBOR.md.
// Records made meanwhile get their time back-computed before sending (txqueue.cpp untimedAction / timeFields).
#pragma once
#include <time.h>

bool clockTrusted();                        // a valid time (> 2025) and set by login / GNSS / NTP since this start
void clockSetFrom(time_t t, const char* src);   // settimeofday(t) (when off > 2 s) + trusted; any task
void clockTrustBegin();                     // setup(): remembers the clock at the wake, registers the NTP callback
// "CLOCK <src> after sleep|start <+-s>s" once per start (the corrected drift), "CLOCK <src> set" without a clock before
bool clockTakeLine(char* out, int cap);
