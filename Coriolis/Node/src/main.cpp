/**
 * Wind Node  -  LiLyGO T-Beam (ESP32, v1.1 or v1.2)
 * =================================================
 * TDMA node: listens for the base-station BEACON, transmits its NodePacket in
 * its slot, and falls back to autonomous jittered transmit if no beacon.
 *
 * Battery savers:
 *   - OLED sleeps after 20 s; wake with the center button (GPIO 38)
 *   - GPS powers DOWN once its fix has settled (stationary meter needs position
 *     once), and keeps hunting through deep sleep until it has one
 *   - CPU dropped to 80 MHz, WiFi/BT off
 *   - Sensors read once per transmit cycle (not on a fast timer)
 *
 * Creature comfort:
 *   - Change the node number in the field: long-press to enter SET NODE ID,
 *     short-press to increment, long-press to save (persists in flash/NVS).
 *     No reflashing to renumber a meter.
 */

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_sleep.h>
#include <esp_system.h>          // esp_restart(), esp_reset_reason()
#include <esp_idf_version.h>     // picks the watchdog API (IDF 4 vs 5)
#include <esp_task_wdt.h>        // watchdog: a frozen node reboots itself

#include "screen.h"
#include "Power.h"
#include "Environment.h"          // BMP085Sensor (baro) + GPSModule (GPS)
#include "telemetry.h"
#include "AttinyFlasher.h"        // ATtiny85 firmware update over I2C
#include "SoftI2CRead.h"          // ATtiny reads that can't stall the loop for 1 s
#include "WindStamp.h"            // when each 1 s ATtiny publish appeared

//#define USE_TSL2591            // uncomment when the TSL2591 is installed
#ifdef USE_TSL2591
  #include "Light.h"
#endif

// ============================================================================
// CONFIGURATION
// ============================================================================
#define DEFAULT_NODE_ID     1        // used only until you set/save one via button
#define MAX_NODE_ID         15

#define I2C_SDA             21
#define I2C_SCL             22
#define GPS_RX_PIN          34
#define GPS_TX_PIN          12
#define ATTINY_ADDR         0x42
#define ATTINY_BYTES        12
#define BUTTON_PIN          38       // center/user button (active low)

#define DISPLAY_TIMEOUT_MS  20000UL  // OLED sleeps after this idle time
#define LONG_PRESS_MS       1200UL
#define EDIT_TIMEOUT_MS     8000UL

#define GPS_SLEEP_AFTER_FIX 1        // 1 = power GPS down once the position has settled
#define AUTO_TX_MS          3000UL   // fallback transmit period (no beacon)
#define AUTO_JITTER_MS      500

// ============================================================================
// DEEP SLEEP (piece 2 of 3 -- see DEEPSLEEP_v6.md)
// ============================================================================
// The base commands sleep by setting BFLAG_SLEEP_CMD in its beacons. We ack
// (FLAG_SLEEP_ACK on our next TX) and drop into ESP32 deep sleep. On each
// timer wake we listen for a beacon: still commanding sleep -> transmit one
// reading and sleep again; not commanding sleep (or BFLAG_WAKE_CMD) -> stay up.
//
// The DUTY CYCLE -- how long we sleep between check-ins -- is chosen LOCALLY
// from battery voltage and temperature (see chooseDutySec). Local is the right
// place for this decision: the node knows its own battery, and different nodes
// can be in different shape (one shaded, one in sun).
#define SLEEP_DUTY_MIN_S     20      // default duty: warm + charged
#define SLEEP_DUTY_MAX_S     300     // deep-winter floor: check in every 5 min
#define SLEEP_LISTEN_MIN_MS  2500UL  // beacon-listen window bounds on wake
#define SLEEP_LISTEN_MAX_MS  16000UL

// ---- I2C bus recovery -------------------------------------------------------
// The ATtiny wind sensor shares the I2C bus with the PMU and OLED. The classic
// failure is a peripheral left holding SDA low mid-byte, which hangs the bus
// and NACKs every subsequent transfer. Recovery escalates:
//   1) after I2C_NACK_LIMIT consecutive failed reads -> clock the bus free
//      (bit-bang up to 9 SCL pulses so a stuck slave finishes its byte) and
//      re-init Wire. This fixes the common hang WITHOUT losing state.
//   2) if that still doesn't help after I2C_RECOVER_LIMIT attempts in a row ->
//      full esp_restart() as a last resort. A reboot counter prevents a boot
//      loop: a node that can't recover falls back to headless/stale operation
//      and keeps transmitting what it can rather than restarting forever.
#define I2C_NACK_LIMIT       5    // consecutive read fails -> attempt bus clear
#define I2C_RECOVER_LIMIT    4    // bus clears that didn't help -> allow a reset
#define I2C_MAX_RESETS       3    // hard cap on self-resets before giving up

// ---- cold-charge cutoff (protect the Li-ion cell) --------------------------
// Charging a lithium cell below freezing plates lithium: permanent capacity
// loss and, worst case, an internal short. The PMU can gate charging but the
// stock T-Beam has no thermistor on the cell, so we enforce it in firmware from
// the BMP180 ambient reading (a proxy: bias the cutoff a few degrees above 0 C
// since the cell may be colder than the air and the sensor lags). Two thresholds
// give hysteresis so charging doesn't chatter near the boundary. The decision is
// re-evaluated on every sensor read, i.e. every awake cycle and every wake from
// deep sleep -- and the PMU keeps the setting while the ESP32 sleeps.
#define COLD_CHARGE_CUTOFF_C   3.0f  // at/below this ambient, DISABLE charging
#define COLD_CHARGE_RESUME_C   6.0f  // only re-ENABLE once we warm past this
// What to do when the temperature is UNREADABLE (BMP180 glitch, or absent) AND
// the node is asleep. 0 = fail safe: no trusted temp -> no charging (default).
// Awake nodes are exempt from the gate entirely and charge regardless, so this
// only affects a DEPLOYED (sleeping) node -- one with no working BMP180 won't
// charge while deployed. Set to 1 if you ever field a baro-less solar node.
#define COLD_CHARGE_FAILSAFE_ALLOW  0
#define SLEEP_SILENT_LIMIT   3       // this many wakes w/o beacon -> assume base
                                     // off, escalate duty to save power
#define BUTTON_WAKE_GRACE_MS 60000UL // after a button wake, ignore sleep cmds
                                     // this long so a human can read the screen

// ============================================================================
// ATtiny wire struct (must match attiny85_wind_sensor.ino)
// ============================================================================
struct AttinyWind { uint16_t speed_avg, speed_sd, dir_avg, dir_sd, gust, rawADC; };

// ============================================================================
// GLOBALS
// ============================================================================
Screen*        screen = nullptr;
AXPManagement  power(I2C_SDA, I2C_SCL);
BMP085Sensor   baro;
GPSModule      gps(Serial1, GPS_RX_PIN, GPS_TX_PIN);
NodeRadio      radio;
Preferences    prefs;
#ifdef USE_TSL2591
  LightSensor  light;
#endif

uint8_t    nodeId = DEFAULT_NODE_ID;
bool       baroOk = false, attinyOk = false;

// ---- state that must SURVIVE deep sleep AND crash resets (RTC slow memory) ----
// Ordinary globals are lost on deep sleep (it's a reboot). Everything the node
// needs to resume without re-doing work lives here: whether we're in sleep
// mode, the duty we chose, the last known TDMA cycle length (sizes the beacon
// listen window), a counter of beacon-less wakes, and -- the big one -- the GPS
// fix. Without the RTC-cached fix, every wake would re-power the GPS and burn
// 30+ s at ~40 mA hunting satellites, which would erase the entire point of
// sleeping.
//
// RTC_NOINIT_ATTR, not RTC_DATA_ATTR: RTC_DATA_ATTR variables are re-initialized
// on EVERY reset except a deep-sleep wake -- including a watchdog, panic,
// brownout or esp_restart(). That silently dropped a deployed node out of sleep
// mode after any crash, and reset the I2C self-reset cap so it could never
// stop. NOINIT memory keeps its contents across those resets; rtcStateInit()
// fills in defaults only on a real power-up / reset-button press, or if the
// magic word says the memory holds garbage.
#define RTC_STATE_MAGIC 0xC0E10A5Cu   // bump whenever the RTC layout changes
RTC_NOINIT_ATTR uint32_t rtcMagic;
RTC_NOINIT_ATTR bool     rtcSleepMode;
RTC_NOINIT_ATTR uint16_t rtcDutySec;
RTC_NOINIT_ATTR uint16_t rtcCycleMs;
RTC_NOINIT_ATTR uint8_t  rtcSilentWakes;
// I2C self-reset counter, persisted so a deployed (sleeping) node can't boot-loop
// on a permanently stuck bus: after I2C_MAX_RESETS it stops resetting and just
// runs degraded. Cleared once a read succeeds (see readAttiny recovery path).
RTC_NOINIT_ATTR uint8_t  rtcI2cResets;
// Failure-run counters, RTC-persisted so escalation accumulates even in sleep
// mode -- there the node reads once per wake then deep-sleeps (a reboot), so
// plain statics would reset every wake and never reach the recovery threshold.
RTC_NOINIT_ATTR uint8_t  rtcNackRun;     // consecutive failed reads
RTC_NOINIT_ATTR uint8_t  rtcClearRun;    // consecutive bus-clears that didn't help
RTC_NOINIT_ATTR bool     rtcGpsFix;       // have a position (maybe still settling)
RTC_NOINIT_ATTR double   rtcLat, rtcLon;
// GPS hunt state (see the GPS section). rtcClockS is a rough node clock in
// seconds: millis() restarts on every wake, so each deep sleep adds its awake
// time and its sleep length here.
RTC_NOINIT_ATTR uint32_t rtcClockS;
RTC_NOINIT_ATTR bool     rtcGpsSettled;    // final position; GPS stays off
RTC_NOINIT_ATTR float    rtcGpsHdop;       // HDOP of the cached position (99 = unknown)
RTC_NOINIT_ATTR uint32_t rtcGpsFirstFixS;  // node clock at the first fix
RTC_NOINIT_ATTR bool     rtcGpsHunting;    // deployed: hunt running (else resting)
RTC_NOINIT_ATTR uint32_t rtcGpsHuntStartS;
RTC_NOINIT_ATTR uint32_t rtcGpsRestUntilS;
RTC_NOINIT_ATTR uint32_t rtcGpsRestS;      // length of the next rest
RTC_NOINIT_ATTR uint16_t rtcGpsHunts;      // hunts that ended without a fix
RTC_NOINIT_ATTR uint16_t rtcGpsCycles;     // power cycles of a silent module
RTC_NOINIT_ATTR uint8_t  rtcGpsQuietWakes; // wakes in a row the module sent nothing
RTC_NOINIT_ATTR uint32_t rtcWakeCount;
// Cold-charge cutoff state, persisted across deep sleep so hysteresis carries
// over between wakes (and matches what the PMU is actually doing). Starts true:
// on a fresh boot charging is allowed until the first reading says otherwise.
RTC_NOINIT_ATTR bool     rtcChargeAllowed;
// Crash bookkeeping: how many unexpected resets since power-up, and the
// reason for the most recent one (esp_reset_reason_t). Packets carry
// FLAG_NODE_RESET for a while after one so the base can log it.
RTC_NOINIT_ATTR uint16_t rtcCrashCount;
RTC_NOINIT_ATTR uint8_t  rtcLastCrash;
RTC_NOINIT_ATTR uint8_t  rtcResetFlagTx;  // packets left to carry FLAG_NODE_RESET
// ATtiny freshness: the ATtiny puts a publish sequence (1..63) in rawADC bits
// 10-15. If it stops changing, its main loop has stalled even though I2C still
// answers. rtcSeqSeen stays false for older ATtiny firmware (bits always 0),
// which keeps the old behaviour.
RTC_NOINIT_ATTR bool     rtcSeqSeen;
RTC_NOINIT_ATTR uint8_t  rtcLastSeq;

void rtcStateDefaults() {
    rtcSleepMode   = false;
    rtcDutySec     = SLEEP_DUTY_MIN_S;
    rtcCycleMs     = (MIN_SLOTS + 1) * SLOT_MS;
    rtcSilentWakes = 0;
    rtcI2cResets   = 0;
    rtcNackRun     = 0;
    rtcClearRun    = 0;
    rtcGpsFix      = false;
    rtcLat = 0; rtcLon = 0;
    rtcClockS        = 0;
    rtcGpsSettled    = false;
    rtcGpsHdop       = 99.0f;
    rtcGpsFirstFixS  = 0;
    rtcGpsHunting    = false;
    rtcGpsHuntStartS = 0;
    rtcGpsRestUntilS = 0;
    rtcGpsRestS      = 0;
    rtcGpsHunts      = 0;
    rtcGpsCycles     = 0;
    rtcGpsQuietWakes = 0;
    rtcWakeCount   = 0;
    rtcChargeAllowed = true;
    rtcCrashCount  = 0;
    rtcLastCrash   = ESP_RST_UNKNOWN;
    rtcResetFlagTx = 0;
    rtcSeqSeen     = false;
    rtcLastSeq     = 0;
    rtcMagic       = RTC_STATE_MAGIC;
}

// GPS (cached once, then powered down)
bool       gpsFixCached = false;
double     cachedLat = 0, cachedLon = 0;
bool       gpsRailOn = false;          // what we last told the PMU about the GPS rail

// sleep bookkeeping (normal RAM -- valid only while awake)
bool       quickWake = false;          // this boot is a timer wake from sleep
bool       buttonGrace = false;        // woken by the button while deployed
uint32_t   buttonWakeMs = 0;           // when that happened (elapsed-time compare)
bool       pendingSleepAck = false;    // next slot TX should carry the ack
uint32_t   lastRadioRetryMs = 0;       // radio.begin() retry pacing
uint32_t   lastAttinyReadMs = 0;       // spacing between ATtiny reads
bool       firstAttinyRead  = true;    // first read since this boot
// ATtiny publish sequence sampled at the very start of a timer wake, so the
// read at transmit time has a reference from THIS boot (see readSensors()).
bool       wakeSeqOk = false;
uint8_t    wakeSeq   = 0;
uint32_t   wakeSeqMs = 0;

// Button-wake grace: a human woke a deployed node to look at it.
static inline bool inButtonGrace() {
    return buttonGrace && (uint32_t)(millis() - buttonWakeMs) < BUTTON_WAKE_GRACE_MS;
}

// wind hold-last-good
AttinyWind lastWind = {0,0,0,0,0,0};
bool       haveWind = false;
uint32_t   lastWindMs = 0;              // when the last successful ATtiny read landed

// How long a held-over wind reading stays trustworthy. The ATtiny publishes a
// fresh 2 s window continuously, so anything older than this means the I2C link
// or the meter itself is down -- past that we mark the wind INVALID rather than
// keep transmitting a stale value that looks live.
#define WIND_STALE_MS  30000UL

// most recent reading (for the display)
NodeReading current;

// TDMA state
bool       synced = false;
uint32_t   beaconLocalMs = 0, lastBeaconAnyMs = 0, lastAutoTx = 0;
uint16_t   slotMs = SLOT_MS, cycleMs = (MIN_SLOTS + 1) * SLOT_MS;
uint8_t    maxSlot = MIN_SLOTS;
uint16_t   nodeMask = 0;      // v4: slot map from the last beacon (bit i => id i scheduled)
uint8_t    mySlot = 0;        // v4: our compact slot this cycle (0 = not scheduled yet)
bool       txThisCycle = false;
uint32_t   txCycleStart = 0;  // local start time of the cycle our last slot TX belonged to

// Missed-beacon flywheel. A node used to transmit only in a cycle whose beacon
// it heard, so one missed beacon cost one reading even though the cycle timing
// was already known. Bench logs (2026-11-15) put about half of all packet loss
// there: the base sent the beacon (the other node answered it) but this node
// didn't hear it. Now, for up to FLYWHEEL_CYCLES cycles after the last beacon
// heard, the node still transmits in its slot at the predicted time, using the
// last beacon's cycle length and slot. It only starts such a transmit within
// FLYWHEEL_START_MS of the slot's start, so a late loop pass never runs into the
// next node's slot. After that the old rule applies (3 cycles with no beacon ->
// unsynced -> autonomous). The slot can only be stale if the base re-planned the
// cycle in the very beacon that was missed, and then for at most these cycles.
#define FLYWHEEL_CYCLES    2
#define FLYWHEEL_START_MS  60
uint32_t   flywheelTx = 0;    // transmits sent on a predicted (unheard) beacon, since boot
uint32_t   lastFlywheelCycle = 0;  // predicted start of the cycle we last flywheel-transmitted in
bool       flywheelEver = false;
// Timed wind readings (WindExt.h): when the last beacon finished arriving, by
// the radio interrupt, and the low byte of its seq, which goes back to the base
// so it knows which of its beacons the times are counted from.
uint32_t   beaconRxMs = 0;
uint8_t    beaconSeqLow = 0;
bool       beaconRef = false;

// UI / display
bool       displayOn = true, editMode = false;
uint32_t   lastActivity = 0, editLastMs = 0, lastDraw = 0;

// button
int        btnPrev = HIGH;
uint32_t   pressStart = 0;
bool       longFired = false;

// ============================================================================
// HELPERS
// ============================================================================
const char* dirName(int deg) {
    static const char* n[] = {"N","NE","E","SE","S","SW","W","NW"};
    int i = ((deg + 22) / 45) % 8; if (i < 0) i += 8; return n[i];
}

// Raw single-shot read of the ATtiny wind sensor. Returns false on any I2C
// failure (NACK / stuck clock / busy bus). No escalation here -- that's
// readAttiny()'s job.
//
// Bit-banged, not Wire: on this core (2.0.x, ESP-IDF 4.4 legacy driver) an
// I2C transaction that never completes is only abandoned after a fixed
// 1000 ms, whatever Wire.setTimeOut() says. Bench 2026-11-15: every failed
// ATtiny read froze the loop for 1006-1007 ms and pushed transmits up to 1 s
// past the TDMA slot (main 2 per 11 min; 10 Hz polling 21). SoftI2CRead gives
// up within ~3 ms instead. Wire is released for the read and set up again
// after, the same way i2cBusClear() does it.
static SoftI2CRead attinyBus(I2C_SDA, I2C_SCL);
static uint32_t attinySoftFail[4] = {0, 0, 0, 0};    // indexed by SoftI2CResult
static bool readAttinyRaw(AttinyWind& w) {
    uint8_t b[ATTINY_BYTES];
    Wire.end();
    si2cTakePins(I2C_SDA, I2C_SCL);
    SoftI2CResult res = attinyBus.read(ATTINY_ADDR, b, ATTINY_BYTES);
    Wire.begin(I2C_SDA, I2C_SCL);
    if (res != SI2C_OK) { attinySoftFail[res & 3]++; return false; }
    w.speed_avg = b[0]|(b[1]<<8); w.speed_sd = b[2]|(b[3]<<8);
    w.dir_avg   = b[4]|(b[5]<<8); w.dir_sd   = b[6]|(b[7]<<8);
    w.gust      = b[8]|(b[9]<<8); w.rawADC   = b[10]|(b[11]<<8);
    return true;
}

// ============================================================================
// TIMED 1 s WIND READINGS
// ============================================================================
// The ATtiny publishes a fresh 2 s average every second. We poll it every
// 100 ms and WindStamper (lib/WindStamp) notes when each publish appeared:
// halfway between two polls 100 ms apart, or, when the publish fell in a longer
// gap (the guard before our slot plus our own ~400 ms transmit), where the
// ATtiny's measured rhythm puts it. A failed poll is skipped, so it no longer
// costs the next publish its time. The newest 1..3 consecutive publishes ride
// along in every data packet. The stall detection and bus recovery stay in
// readSensors() / readAttiny(), which run unchanged at each transmit (its read
// also feeds the stamper, so the transmit path adds no I2C traffic).
//
// Bench 2026-11-15: a failed ATtiny read through Wire froze the loop for a
// fixed ~1 s and pushed our transmit past its slot; polling 10x a second made
// that 10x more frequent. readAttinyRaw() is now bit-banged and gives up in a
// few ms. As a second line of defence the poll also stays off the bus in the
// SEC_SLOT_GUARD_MS before our slot (the transmit's own read covers it).
#define SEC_POLL_MS        100
#define SEC_SLOT_GUARD_MS  250
static WindStamper stamper;
static uint32_t    secNextPollMs = 0;
static uint8_t     secFailRun = 0;

// True in the last SEC_SLOT_GUARD_MS before our TDMA slot starts.
static bool nearMySlot(uint32_t now) {
    if (!synced || mySlot < 1 || cycleMs == 0) return false;
    uint32_t myOffset = (uint32_t)mySlot * slotMs;
    uint32_t into  = (uint32_t)(now - beaconLocalMs) % cycleMs;
    uint32_t until = (myOffset >= into) ? myOffset - into : myOffset + cycleMs - into;
    return until < SEC_SLOT_GUARD_MS;
}

// Note a frame read at `now` (millis() just before the read started).
static void secObserve(const AttinyWind& w, uint32_t now) {
    stamper.observe((uint8_t)(w.rawADC >> 10), w.speed_avg, w.dir_avg, now);
}

static void pollWindSeconds() {
    uint32_t now = millis();
    if ((int32_t)(now - secNextPollMs) < 0) return;
    if (nearMySlot(now)) return;           // our transmit's read covers this stretch
    // A dead or stuck ATtiny fails every read. After a few misses, try only
    // every 2 s; readSensors() owns the recovery.
    secNextPollMs = now + (secFailRun >= 3 ? 2000 : SEC_POLL_MS);
    AttinyWind w;
    if (!readAttinyRaw(w)) {               // a failed soft read already freed the bus
        if (secFailRun < 255) secFailRun++;
        stamper.failedPoll();
        return;
    }
    secFailRun = 0;
    secObserve(w, now);
}

void readSensors(NodeReading& r);

// Read the sensors and send one data packet, with the timed readings when we
// have them. Every regular transmit goes through here.
static NodeReading sendReading(bool ackSleep) {
    NodeReading r; readSensors(r);         // its ATtiny read also feeds the history
    WindExt e;
    bool hasExt = stamper.build(e, millis(), r.windValid, synced && beaconRef, beaconRxMs, beaconSeqLow);
    radio.sendData(r, nodeId, ackSleep, hasExt ? &e : nullptr);
    return r;
}

// Clock a stuck I2C bus free. A slave that was interrupted mid-byte can hold
// SDA low forever; pulsing SCL lets it finish its transaction and release the
// line. We end the Wire driver, bit-bang up to 9 SCL pulses (a full byte + ack)
// while SDA is released, issue a manual STOP, then re-init Wire. No reboot, no
// lost state -- this alone clears the common hang.
static void i2cBusClear() {
    Wire.end();
    pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
    pinMode(I2C_SDA, INPUT_PULLUP);              // release SDA, watch it
    for (uint8_t i = 0; i < 9 && digitalRead(I2C_SDA) == LOW; i++) {
        digitalWrite(I2C_SCL, LOW);  delayMicroseconds(5);
        digitalWrite(I2C_SCL, HIGH); delayMicroseconds(5);
    }
    // manual STOP: SDA low->high while SCL high
    pinMode(I2C_SDA, OUTPUT_OPEN_DRAIN);
    digitalWrite(I2C_SDA, LOW);  delayMicroseconds(5);
    digitalWrite(I2C_SCL, HIGH); delayMicroseconds(5);
    digitalWrite(I2C_SDA, HIGH); delayMicroseconds(5);
    Wire.begin(I2C_SDA, I2C_SCL);
}

// ATtiny read with tiered bus recovery. Most calls just succeed and reset the
// failure counters. On a run of failures it clears the bus; if clearing the bus
// repeatedly fails to help, it allows a bounded self-reset (RTC-counted so a
// permanently stuck node degrades gracefully instead of boot-looping).
bool readAttiny(AttinyWind& w) {
    if (readAttinyRaw(w)) {          // success -> everything resets
        rtcNackRun = 0; rtcClearRun = 0; rtcI2cResets = 0;
        return true;
    }

    if (++rtcNackRun < I2C_NACK_LIMIT) return false;  // tolerate a few, stay degraded

    // Threshold hit -> try to clock the bus free and read once more.
    Serial.printf("[i2c] %u consecutive NACKs -> bus clear\n", rtcNackRun);
    i2cBusClear();
    rtcNackRun = 0;
    if (readAttinyRaw(w)) { rtcClearRun = 0; rtcI2cResets = 0; return true; }

    // Bus clear didn't restore comms.
    if (++rtcClearRun < I2C_RECOVER_LIMIT) return false;
    rtcClearRun = 0;

    // Last resort: bounded self-reset. Skip once the cap is hit so a hard-stuck
    // node keeps running headless/stale rather than restarting forever.
    if (rtcI2cResets < I2C_MAX_RESETS) {
        rtcI2cResets++;
        Serial.printf("[i2c] bus unrecoverable -> self-reset %u/%u\n",
                      rtcI2cResets, I2C_MAX_RESETS);
        Serial.flush();
        esp_restart();               // no return
    }
    Serial.println(F("[i2c] reset cap reached -> running degraded (wind invalid)"));
    return false;
}

// Cold-charge decision with hysteresis. `prevAllowed` is the current state, so
// the band between CUTOFF and RESUME holds whatever we were doing (no chatter).
// Unreadable temperature falls back to COLD_CHARGE_FAILSAFE_ALLOW.
bool decideCharge(float tempC, bool tempValid, bool prevAllowed) {
    if (!tempValid) return (bool)COLD_CHARGE_FAILSAFE_ALLOW;   // no trusted temp
    if (prevAllowed) return tempC >  COLD_CHARGE_CUTOFF_C;     // charging -> cut when cold
    else             return tempC >= COLD_CHARGE_RESUME_C;     // held off -> resume when warm
}

// Apply the cutoff to the PMU, but only when the state actually changes and the
// PMU accepted the call -- so we don't spam I2C, and we retry if the PMU wasn't
// ready. Called at the end of readSensors, i.e. on every awake cycle and on
// every wake from deep sleep, which is exactly the "re-probe on wake" behaviour.
void applyColdChargePolicy(const NodeReading& r) {
    // Cold-charge protection applies ONLY to deployed nodes -- ones in, or
    // entering, sleep mode (the permanently-stationed solar units that sit
    // unattended through winter). An AWAKE node is attended and runs its radio
    // continuously, so it rarely net-charges in the cold and is allowed to charge
    // WITHOUT the temperature gate -- and doesn't need a working BMP180 to charge.
    // (Note: awake does not strictly mean above freezing -- you can shoot below 0
    // -- but an awake node's high, steady draw makes cold-charging a non-issue.)
    bool sleeping = rtcSleepMode || pendingSleepAck;   // pendingSleepAck => this is
                                                       // the transition-to-sleep cycle
    bool allow = sleeping ? decideCharge(r.temperatureC, r.baroValid, rtcChargeAllowed)
                          : true;                      // awake -> unconditional charge
    if (allow == rtcChargeAllowed) return;
    if (power.setChargeEnable(allow)) {
        rtcChargeAllowed = allow;
        if (allow)
            Serial.println(F("[charge] ENABLED"));
        else if (r.baroValid)
            Serial.printf("[charge] DISABLED -- cold-guard (ambient %.1f C <= %.1f)\n",
                          r.temperatureC, (float)COLD_CHARGE_CUTOFF_C);
        else
            Serial.println(F("[charge] DISABLED -- temp unreadable while asleep (fail-safe)"));
    }
}

// Sample the ATtiny's publish sequence once at the start of a timer wake. The
// check-in read happens after the beacon wait and the slot delay, normally well
// over a second later, which gives readSensors() two samples from one boot to
// tell a stalled ATtiny from the 63 s sequence wrap. Plain single read: no bus
// recovery and no failure counting here, the real read at transmit time owns that.
void noteAttinyWakeSeq() {
    AttinyWind w;
    if (readAttinyRaw(w)) {
        wakeSeq   = (uint8_t)(w.rawADC >> 10);
        wakeSeqMs = millis();
        wakeSeqOk = true;
    }
}

// Read every sensor into r (called once per transmit cycle).
void readSensors(NodeReading& r) {
    AttinyWind w;
    uint32_t readAt = millis();
    attinyOk = readAttiny(w);
    if (attinyOk) {
        secObserve(w, readAt);             // timed 1 s history (see pollWindSeconds)
        // Only count the read as FRESH if the ATtiny's publish sequence moved.
        // It publishes every 1 s, so two reads >= 1.5 s apart (or across a
        // deep sleep) with the same sequence mean its sampling loop is stuck.
        uint8_t seq = (uint8_t)(w.rawADC >> 10);
        bool fresh = true;
        if (seq == 0) {
            // Seq-aware ATtiny with no data yet: it just reset, or it just woke
            // from the power-down we sent before deep sleep (its first publish
            // comes 1 s after the wake). Not a stall, but nothing to use either.
            fresh = !rtcSeqSeen;
        } else {
            if (rtcSeqSeen && seq == rtcLastSeq) {
                if (!firstAttinyRead) {
                    // Same boot: no new publish in 1.5 s or more is a stall.
                    fresh = (uint32_t)(millis() - lastAttinyReadMs) < 1500;
                } else if (wakeSeqOk) {
                    // First read after a deep sleep. The sequence is only 6 bits
                    // and wraps every 63 publishes (about 63 s), so after a 60 s
                    // nap it can land on the SAME value with the ATtiny perfectly
                    // healthy. Matching the value from before the sleep is
                    // therefore not proof of a stall. Require that it has also
                    // not moved since the sample taken at the start of this wake.
                    // If that sample is too recent to tell, give the benefit of
                    // the doubt: a real stall is caught on the next wake.
                    fresh = !(seq == wakeSeq && (uint32_t)(millis() - wakeSeqMs) >= 1500);
                }
                // First read of a boot with no wake sample (cold boot, awake
                // mode): nothing from this boot to compare with yet, so accept
                // it. The next read, a cycle later, settles it.
            }
            rtcSeqSeen = true;
            rtcLastSeq = seq;
        }
        firstAttinyRead  = false;
        lastAttinyReadMs = millis();
        if (fresh) { lastWind = w; haveWind = true; lastWindMs = millis(); }
        else Serial.println(F("[ATtiny] frame not updated -- sensor stalled or just reset"));
    }
    if (haveWind) {
        r.windSpeed   = lastWind.speed_avg / 100.0f;
        r.windSpeedSd = lastWind.speed_sd  / 100.0f;
        r.windDir     = lastWind.dir_avg   / 10.0f;
        r.windDirSd   = lastWind.dir_sd    / 10.0f;
        r.windGust    = lastWind.gust      / 100.0f;
    }
    // Tell the receiver whether to trust these numbers at all. If we've never
    // read the meter, or the last good read has gone stale, the fields above
    // are 0 or old -- flagging that is what stops a dead anemometer from
    // quietly pulling the network's weighted average toward "calm".
    r.windValid = haveWind && ((uint32_t)(millis() - lastWindMs) < WIND_STALE_MS);
    if (!r.windValid && haveWind)
        Serial.println(F("[ATtiny] wind STALE -- transmitting as invalid"));
    if (baroOk) {
        r.temperatureC = baro.readTemperatureC();
        r.pressurePa   = baro.readPressurePa();
        r.baroValid    = (r.pressurePa > 30000.0f && r.pressurePa < 120000.0f);
    }
#ifdef USE_TSL2591
    r.lightValid = light.readLux(r.lightLux);
#else
    r.lightValid = false;
#endif
    r.gpsValid  = gpsFixCached;
    r.latitude  = cachedLat;
    r.longitude = cachedLon;
    r.batteryVolts = power.getBatteryVoltage();
    // Every readSensors() feeds exactly one transmit, so count the flag down here.
    r.nodeReset = (rtcResetFlagTx > 0);
    if (rtcResetFlagTx > 0) rtcResetFlagTx--;
    current = r;

    // Gate charging on temperature (cold-guard) -- but only while asleep or
    // entering sleep; awake nodes charge unconditionally (see applyColdChargePolicy).
    // The PMU holds the setting through deep sleep, so a deployed cell that drops
    // below freezing stays uncharged until it warms.
    applyColdChargePolicy(r);
}

void printReading(const NodeReading& r) {
    float tF = r.temperatureC * 9.0f / 5.0f + 32.0f;    // imperial
    float pHg = r.pressurePa / 3386.389f;
    Serial.println(F("------------------------------------------------"));
    if (synced)
        Serial.printf("Node %d  [TDMA synced]  slot %u/%u\n", nodeId, mySlot, maxSlot);
    else
        Serial.printf("Node %d  [autonomous]\n", nodeId);
    Serial.printf("  Wind speed   : %5.2f mph  (SD %4.2f)  gust %.2f\n",
                  r.windSpeed, r.windSpeedSd, r.windGust);
    Serial.printf("  Wind dir     : %5.1f deg %-2s (SD %4.1f)\n",
                  r.windDir, dirName((int)r.windDir), r.windDirSd);
    if (r.baroValid) Serial.printf("  Temp / Baro  : %.1f F   %.2f inHg\n", tF, pHg);
    else             Serial.println(F("  Temp / Baro  : --  (BMP180 absent)"));
    if (r.lightValid) Serial.printf("  Light        : %.1f lux\n", r.lightLux);
    else              Serial.println(F("  Light        : --  (no TSL2591)"));
    if (r.gpsValid) Serial.printf("  GPS          : %.6f, %.6f  (HDOP %.1f, %s)\n", r.latitude, r.longitude,
                                  rtcGpsHdop, rtcGpsSettled ? "settled" : "settling");
    else            Serial.printf("  GPS          : -- (acquiring, %d satellites in view)\n", gps.satsInView());
    Serial.printf("  Battery      : %.2f V (%d%%)\n",
                  r.batteryVolts, (int)power.getBatteryPercentage());
}

// ============================================================================
// WATCHDOG + RESET REASON
// ============================================================================
// Nothing used to catch a hang: a node that froze while asleep (screen dark,
// radio silent) stayed frozen until someone pressed reset. The task watchdog
// now reboots the ESP32 if setup()/loop()/a check-in stops feeding it for
// WDT_TIMEOUT_S. Because sleep state now survives that reboot, a node that
// was deployed asleep goes straight back to its check-in cycle.
#define WDT_TIMEOUT_S        30      // longest legit stall is a ~16 s listen window
#define RESET_FLAG_PACKETS   20      // packets that carry FLAG_NODE_RESET after a crash

void armWatchdog() {
#if ESP_IDF_VERSION_MAJOR >= 5
    esp_task_wdt_config_t cfg = { .timeout_ms = WDT_TIMEOUT_S * 1000,
                                  .idle_core_mask = (1 << 0),
                                  .trigger_panic = true };
    if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
    esp_task_wdt_init(WDT_TIMEOUT_S, true);   // IDF 4.x: reconfigures if already up
#endif
    esp_task_wdt_add(NULL);                   // watch the Arduino loop task
}
inline void feedWatchdog() { esp_task_wdt_reset(); }

// Start the LoRa radio, retrying up to `attempts` times. radio.begin() resets
// and reconfigures the SX1276, so calling it again after a failure is safe.
#define RADIO_RETRY_MS  10000UL   // awake: retry a dead radio this often
bool startRadio(uint8_t attempts) {
    for (uint8_t i = 0; i < attempts; i++) {
        if (radio.begin()) return true;
        feedWatchdog();
        delay(200);
    }
    return false;
}

const char* resetReasonName(int r) {
    switch (r) {
        case ESP_RST_POWERON:   return "power-on / reset button";
        case ESP_RST_EXT:       return "external reset";
        case ESP_RST_SW:        return "software restart";
        case ESP_RST_PANIC:     return "crash (panic)";
        case ESP_RST_INT_WDT:   return "interrupt watchdog";
        case ESP_RST_TASK_WDT:  return "task watchdog (hang)";
        case ESP_RST_WDT:       return "other watchdog";
        case ESP_RST_DEEPSLEEP: return "deep-sleep wake";
        case ESP_RST_BROWNOUT:  return "brownout (supply dipped)";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "unknown";
    }
}

// Was this boot caused by a fault rather than a person or a sleep timer?
bool isUnexpectedReset(esp_reset_reason_t r) {
    return r == ESP_RST_SW || r == ESP_RST_PANIC || r == ESP_RST_INT_WDT ||
           r == ESP_RST_TASK_WDT || r == ESP_RST_WDT || r == ESP_RST_BROWNOUT;
}

// ============================================================================
// GPS: keep trying until there is a good fix -- awake AND deployed
// ============================================================================
// The meter is stationary, so it needs its position once -- but it has to
// actually GET it. Before, the GPS only ran while the node was awake. A node
// put to sleep before its first fix (a slow cold start, or switched on indoors
// and then carried out) had the GPS off through every sleep and on only for
// the 2-16 s of each check-in, far too short for a cold start, so it never got
// a fix while deployed. And the very first fix was kept as final, however poor.
//
// Now:
//   - awake: the GPS runs until the position has settled, with no time limit
//   - deployed with no fix: the GPS rail STAYS ON through deep sleep (the PMU
//     powers it independently of the ESP32), so the module keeps tracking
//     between check-ins and each wake just reads what it has found. A hunt has
//     a budget (GPS_HUNT_S); a hunt that finds nothing rests the GPS, then
//     tries again. Rests double from GPS_REST_MIN_S up to GPS_REST_MAX_S and
//     stay there, so a node keeps trying forever at a bounded battery cost.
//     While the battery is low it doesn't spend power on the hunt.
//   - first fix: published at once (packets carry it), but the GPS stays on
//     until the position settles: HDOP <= GPS_HDOP_SETTLE after at least
//     GPS_SETTLE_MIN_S, or GPS_SETTLE_MAX_S with any fix. The best fix wins
//     (lowest HDOP, the later one on a tie). Then the GPS powers down for good.
//   - a 2D fix (fewer than 4 satellites) is never used: it can be far off.
//   - a module that sends nothing at all is power-cycled (gpsLinkWatch).
#ifndef GPS_HDOP_SETTLE
#define GPS_HDOP_SETTLE      2.0f
#endif
#ifndef GPS_SETTLE_MIN_S
#define GPS_SETTLE_MIN_S     30
#endif
#ifndef GPS_SETTLE_MAX_S
#define GPS_SETTLE_MAX_S     300      // 5 min
#endif
#ifndef GPS_HUNT_S
#define GPS_HUNT_S           900      // 15 min of GPS-on time per hunt
#endif
#ifndef GPS_REST_MIN_S
#define GPS_REST_MIN_S       1800     // first rest: 30 min
#endif
#ifndef GPS_REST_MAX_S
#define GPS_REST_MAX_S       21600    // longest rest: 6 h
#endif
#define GPS_HUNT_MIN_BATT_V  3.50f    // deployed below this: no hunting (~20%)
#define GPS_WAKE_READ_MS     1500UL   // a hunting wake reads the GPS at least this long
#define GPS_SILENT_MS        10000UL  // no byte from the module this long -> power-cycle it
#define GPS_SILENT_MAX_MS    300000UL // ...waiting twice as long after each try, up to 5 min

static inline uint32_t nodeClockS() { return rtcClockS + millis() / 1000; }

// Switch the GPS rail, starting the UART the first time it is needed.
static void gpsRail(bool on) {
    if (on) {
        bool wasOff = !gpsRailOn;
        if (wasOff) { power.gpsPower(true); gpsRailOn = true; }
        if (!gps.isStarted()) gps.begin();
        else if (wasOff) gps.restart();
    } else if (gpsRailOn) {
        power.gpsPower(false);
        gpsRailOn = false;
    }
}

// Should the GPS be powered right now? Also moves a deployed node's hunt/rest
// schedule along, so call it at the decision points (boot, before each sleep,
// every few seconds while awake) rather than in a tight loop.
static bool gpsShouldRun(float battV) {
    if (rtcGpsSettled) return !GPS_SLEEP_AFTER_FIX;
    if (rtcGpsFix) return true;                     // a fix is settling: finish that
    if (!rtcSleepMode) return true;                 // awake: keep trying the whole time
    uint32_t now = nodeClockS();
    if (!rtcGpsHunting) {
        if ((int32_t)(now - rtcGpsRestUntilS) < 0) return false;     // resting
        rtcGpsHunting = true;
        rtcGpsHuntStartS = now;
        Serial.printf("[GPS] rest over -- hunting for a fix again (try %u)\n", rtcGpsHunts + 1);
    }
    if (now - rtcGpsHuntStartS >= GPS_HUNT_S) {
        rtcGpsHunting = false;
        rtcGpsHunts++;
        if (rtcGpsRestS < GPS_REST_MIN_S) rtcGpsRestS = GPS_REST_MIN_S;
        rtcGpsRestUntilS = now + rtcGpsRestS;
        Serial.printf("[GPS] no fix in %u min of hunting -- GPS off, trying again in %lu min\n",
                      (unsigned)(GPS_HUNT_S / 60), (unsigned long)(rtcGpsRestS / 60));
        rtcGpsRestS = (rtcGpsRestS * 2 > GPS_REST_MAX_S) ? GPS_REST_MAX_S : rtcGpsRestS * 2;
        return false;
    }
    if (battV > 0 && battV < GPS_HUNT_MIN_BATT_V) return false;     // save the battery
    return true;
}

// A node entering sleep mode from awake starts a fresh hunt if it has no fix:
// it may just have been carried out to where it can see the sky.
static void enterSleepMode() {
    if (!rtcSleepMode) {
        rtcGpsHunting    = true;
        rtcGpsHuntStartS = nodeClockS();
        rtcGpsRestS      = GPS_REST_MIN_S;
    }
    rtcSleepMode   = true;
    rtcSilentWakes = 0;
}

// The module stopped sending anything: power-cycle it and start over.
static void gpsLinkWatch() {
    static uint32_t silentMs = GPS_SILENT_MS;
    static uint8_t  rebaudNotes = 0;
    switch (gps.linkCheck(silentMs)) {
    case GPS_LINK_OK:
        silentMs = GPS_SILENT_MS;
        break;
    case GPS_LINK_REBAUD:
        if (rebaudNotes < 6) {                     // serial lines cost packets: keep it short
            rebaudNotes++;
            Serial.printf("[GPS] data not decoding -- trying %lu baud\n", (unsigned long)gps.baud());
        }
        break;
    case GPS_LINK_SILENT:
        if (rtcGpsCycles < 0xFFFF) rtcGpsCycles++;
        Serial.printf("[GPS] no data from the module for %lu s -- power-cycling it (%u so far)\n",
                      (unsigned long)(silentMs / 1000), rtcGpsCycles);
        power.gpsPower(false);
        feedWatchdog();
        delay(300);
        power.gpsPower(true);
        gps.restart();
        silentMs = (silentMs * 2 > GPS_SILENT_MAX_MS) ? GPS_SILENT_MAX_MS : silentMs * 2;
        break;
    default:
        break;
    }
}

static void gpsSettleNow(const char* why) {
    rtcGpsSettled = true;
    Serial.printf("[GPS] position settled (%s): %.6f, %.6f  HDOP %.1f%s\n",
                  why, cachedLat, cachedLon, rtcGpsHdop,
                  GPS_SLEEP_AFTER_FIX ? " -- GPS off" : "");
#if GPS_SLEEP_AFTER_FIX
    gpsRail(false);
#endif
}

// Read the GPS: take new fixes, settle the position, watch the link. Cheap;
// call it on every loop pass and from every busy-wait while the rail is on.
static void serviceGps() {
    if (!gpsRailOn || !gps.isStarted()) return;
    if (rtcGpsSettled) { gps.drain(); return; }
    double la, lo; float h; int sats;
    if (gps.newFix(la, lo, h, sats) && (sats < 0 || sats >= 4)) {
        uint32_t now = nodeClockS();
        if (!rtcGpsFix) {
            rtcGpsFix = true;
            rtcGpsFirstFixS = now;
            rtcGpsHdop = h;
            rtcLat = cachedLat = la; rtcLon = cachedLon = lo;
            gpsFixCached = true;
            Serial.printf("[GPS] fix: %.6f, %.6f  HDOP %.1f, %d sats -- settling\n", la, lo, h, sats);
        } else if (h <= rtcGpsHdop) {              // as good or better: take the newer one
            rtcGpsHdop = h;
            rtcLat = cachedLat = la; rtcLon = cachedLon = lo;
        }
    }
    if (rtcGpsFix) {
        uint32_t held = nodeClockS() - rtcGpsFirstFixS;
        if (held >= GPS_SETTLE_MIN_S && rtcGpsHdop <= GPS_HDOP_SETTLE) { gpsSettleNow("good HDOP"); return; }
        if (held >= GPS_SETTLE_MAX_S)                                  { gpsSettleNow("best within the time limit"); return; }
    }
    gpsLinkWatch();
}

// ============================================================================
// DEEP SLEEP ENGINE
// ============================================================================
// Pick the sleep duration from battery voltage and temperature.
//
// Design intent (matches the project spec):
//   - warm + solar keeping the pack full  -> 20 s duty ("on briefly every 20s")
//   - pack sagging                        -> stretch toward minutes
//   - below freezing                      -> 5 min floor. Cold is double
//     trouble: Li-ion capacity drops hard below 0 C AND charging a frozen
//     lithium cell damages it, so most solar chargers stop entirely -- the
//     node must assume it's running on stored energy only.
//   - a genuinely full pack (>4.15 V means the panel is actively holding it
//     at absorption voltage) buys back speed even when cold, because energy
//     is provably coming in.
//
// Voltage is read at wake, AFTER the radio has been on for a moment, so it
// reflects loaded voltage -- thresholds are set for that.
uint16_t chooseDutySec(float battV, float tempC, bool tempValid) {
    // Stay at the 20 s baseline until the cell is nearly empty (~10%),
    // then jump to the max to protect what's left. The battery percentage
    // formula (battPctFromVolts) is linear: (v - 3.3) / 0.9 * 100, so
    // 10% corresponds to ~3.39 V; we use 3.40 V as a clean boundary.
    // Previous code started extending sleep at 4.05 V (~83%), which caused
    // 40-90 s cycles even on a healthy, partially-charged cell. Removed.
    uint16_t duty = SLEEP_DUTY_MIN_S;                  // 20 s baseline
    if (battV > 0 && battV < 3.40f)
        duty = SLEEP_DUTY_MAX_S;                       // <= ~10% -- protect battery
    else if (battV <= 0)
        duty = 60;                                     // can't read the battery (PMU or
                                                       // bus trouble): don't assume it's fine
    // Temperature overrides (cold conserves more aggressively than low battery).
    if (tempValid) {
        if (tempC < 0.0f)      duty = max(duty, (uint16_t)SLEEP_DUTY_MAX_S);
        else if (tempC < 5.0f) duty = max(duty, (uint16_t)60);
    }
    if (duty < SLEEP_DUTY_MIN_S) duty = SLEEP_DUTY_MIN_S;
    if (duty > SLEEP_DUTY_MAX_S) duty = SLEEP_DUTY_MAX_S;
    return duty;
}

// Tell the ATtiny wind sensor to power down until we wake. It sits on the
// 3.3 V rail that stays on through deep sleep, and running flat out with its
// LED blinking it drew more than the rest of the sleeping board. Powered down
// it takes about 1 uA, and the first I2C start condition on the bus wakes it,
// which is power.init() in setup() on our next boot, so nothing here has to
// wake it again. Any I2C transaction would also wake it, so this must be the
// LAST one before esp_deep_sleep_start(). An ATtiny sketch older than this
// command ignores it and stays awake, as before.
#define ATTINY_CMD_SLEEP  0x02
static void attinyPowerDown() {
    Wire.beginTransmission(ATTINY_ADDR);
    Wire.write(ATTINY_CMD_SLEEP);
    Wire.write(0x00);
    uint8_t err = Wire.endTransmission();
    Serial.printf("[sleep] ATtiny power-down %s\n", err == 0 ? "sent" : "NOT acked");
    Serial.flush();
}

// Enter deep sleep for `sec` seconds. Wakes on the timer OR the center button
// (GPIO 38, active low) so a human can always bring a node up by hand.
// gpsAllowed = false forces the GPS off for this sleep (brownout rest).
void enterDeepSleep(uint16_t sec, bool gpsAllowed = true) {
    // GPS: still hunting or settling -> leave the rail on through the sleep so
    // the module keeps tracking (see the GPS section). Read it for at least
    // GPS_WAKE_READ_MS first, so a fix it already has is picked up this wake.
    bool keepGps = false;
    const char* gpsNote = "";
    if (gpsAllowed) {
        float battV = power.getBatteryVoltage();
        keepGps = gpsShouldRun(battV);
        if (keepGps && gpsRailOn && gps.isStarted()) {
            while (gps.msSinceStart() < GPS_WAKE_READ_MS && gpsRailOn && !rtcGpsSettled) {
                serviceGps();
                feedWatchdog();
                delay(5);
            }
            keepGps = gpsShouldRun(battV);
            // A module that sent nothing on two wakes in a row gets its rail
            // switched off for one sleep: that power-cycles it.
            if (keepGps && gps.msSinceStart() >= 1000) {
                if (gps.heardSinceStart()) rtcGpsQuietWakes = 0;
                else if (++rtcGpsQuietWakes >= 2) {
                    rtcGpsQuietWakes = 0;
                    if (rtcGpsCycles < 0xFFFF) rtcGpsCycles++;
                    keepGps = false;
                    gpsNote = ", GPS silent: off this sleep to reset it";
                }
            }
        }
        if (keepGps) gpsNote = rtcGpsFix ? ", GPS on (settling the fix)" : ", GPS on (hunting)";
    }
    Serial.printf("[sleep] entering deep sleep for %u s (wake #%lu)%s\n",
                  sec, (unsigned long)rtcWakeCount, gpsNote);
    Serial.flush();
    if (screen) { screen->powerOff(); }
    radio.sleepRadio();                    // SX1276 -> ~1 uA sleep mode
    power.gpsPower(keepGps);               // GPS rail off unless still hunting
    gpsRailOn = keepGps;
    attinyPowerDown();                     // last I2C transaction (see above)
    rtcClockS += (millis() + 500) / 1000 + sec;   // node clock: this wake + the sleep
    esp_sleep_enable_timer_wakeup((uint64_t)sec * 1000000ULL);
    // Button = manual wake. If the line is already low (stuck button, water in
    // the switch), arming a level wake would wake us instantly forever, so
    // fall back to timer-only for this sleep.
    if (digitalRead(BUTTON_PIN) == HIGH)
        esp_sleep_enable_ext0_wakeup(GPIO_NUM_38, 0);
    else
        Serial.println(F("[sleep] button reads pressed -- timer wake only"));
    esp_deep_sleep_start();                // never returns
}

// Read sensors + choose the next duty from the freshest numbers we have.
uint16_t nextDuty(const NodeReading& r) {
    uint16_t d = chooseDutySec(r.batteryVolts, r.temperatureC, r.baroValid);
    rtcDutySec = d;
    return d;
}

// Slot for a sleep check-in from a node the beacon has NOT scheduled (the base
// has not heard us since this wake, or we were per-node-slept and the base
// dropped our bit from node_mask).
//
// The base's cycle is: slot 0 = beacon, slots 1..scheduled = the nodes in
// node_mask, spare slots up to the MIN_SLOTS floor, then one guard slot. The
// scheduled slots belong to nodes that are AWAKE and transmit in them every
// cycle, so a check-in must not land there: with per-node sleep the old
// "(id-1) % scheduled + 1" rule always picked a slot whose owner was
// transmitting, and the check-in collided with it every single time.
//
// Borrow one of the SPARE slots instead. Only when the cycle has none (MIN_SLOTS
// or more nodes scheduled) fall back to sharing a scheduled slot as before.
// With nothing scheduled this gives the same slots 1..MIN_SLOTS as it always did.
#define CHECKIN_GUARD_SLOTS 1   // must match BEACON_GUARD_SLOTS on the receiver
static uint8_t borrowCheckInSlot(uint8_t scheduled, uint16_t slotMsB, uint16_t cycleMsB,
                                 uint8_t id) {
    uint16_t total = slotMsB ? (uint16_t)(cycleMsB / slotMsB) : 0;   // beacon + nodes + guard
    uint16_t lastFree = (total > CHECKIN_GUARD_SLOTS)                // last slot before the guard
                        ? (uint16_t)(total - 1 - CHECKIN_GUARD_SLOTS) : 0;
    uint8_t idx = (uint8_t)(id ? id - 1 : 0);
    if (lastFree > scheduled)
        return (uint8_t)(scheduled + 1 + (idx % (lastFree - scheduled)));
    uint8_t denom = scheduled ? scheduled : MIN_SLOTS;               // guard /0
    return (uint8_t)((idx % denom) + 1);
}

// One complete sleep-mode CHECK-IN, run straight from setup() on a timer wake.
// Listens for a beacon, and:
//   beacon w/ SLEEP  -> TX one reading in our slot (ack'd), sleep again
//   beacon w/o SLEEP -> base wants us awake: return and fall into normal loop
//   no beacon at all -> count it; after SLEEP_SILENT_LIMIT, double the duty
//                       (base is off -- conserve until it comes back)
// Never returns except in the stay-awake case.
void sleepCheckIn() {
    rtcWakeCount++;
    uint32_t listenMs = (uint32_t)rtcCycleMs * 2 + 500;
    if (listenMs < SLEEP_LISTEN_MIN_MS) listenMs = SLEEP_LISTEN_MIN_MS;
    if (listenMs > SLEEP_LISTEN_MAX_MS) listenMs = SLEEP_LISTEN_MAX_MS;
    Serial.printf("[sleep] check-in: listening %lu ms for beacon\n", (unsigned long)listenMs);

    uint32_t t0 = millis();
    BeaconPacket b;
    while (millis() - t0 < listenMs) {
        if (radio.pollBeacon(b)) {
            rtcCycleMs = b.cycle_ms;                       // keep the window sized right
            rtcSilentWakes = 0;
            // v5: stay awake only if NEITHER the fleet flag NOR our own per-node
            // bit commands sleep. Either one keeps us asleep.
            bool sleepMe = (b.flags & BFLAG_SLEEP_CMD) || ((b.sleep_mask >> nodeId) & 1u);
            if (!sleepMe) {
                Serial.println(F("[sleep] beacon says WAKE -- staying up"));
                rtcSleepMode = false;
                return;                                    // fall into normal loop
            }
            // Base still wants sleep: transmit one reading in our TDMA slot.
            uint32_t beaconAt = millis();
            // v4: our slot is our rank in node_mask. If we're not scheduled (the
            // base hasn't heard us since this unsynchronized wake, OR -- v5 -- we
            // were per-node-slept and the base already dropped our bit from
            // node_mask), borrow a spare slot to squeeze in this one ack. See
            // borrowCheckInSlot() for why it must not be a scheduled node's slot.
            uint8_t  slotId = beaconSlotOf(b.node_mask, nodeId);
            if (slotId == 0)
                slotId = borrowCheckInSlot(b.max_slot, b.slot_ms, b.cycle_ms, nodeId);
            uint32_t myOffset = (uint32_t)slotId * b.slot_ms;
            while (millis() - beaconAt < myOffset) { serviceGps(); delay(1); }
            NodeReading r; readSensors(r);
            radio.sendData(r, nodeId, /*ackSleep=*/true);
            enterDeepSleep(nextDuty(r));                   // no return
        }
        serviceGps();
        delay(2);
        feedWatchdog();
    }

    // Silence. Base off, out of range, or we straddled its beacon badly.
    rtcSilentWakes++;
    Serial.printf("[sleep] no beacon (%u consecutive)\n", rtcSilentWakes);

    // Still check battery and temperature, so the cold-charge cutoff and the
    // duty keep tracking conditions while the base is off. Before, a node
    // whose base was down for days never re-evaluated charging.
    uint8_t keepFlag = rtcResetFlagTx;      // nothing is sent on this path, so
    NodeReading r; readSensors(r);          // don't use up a reset-flag packet
    rtcResetFlagTx = keepFlag;
    uint16_t d = chooseDutySec(r.batteryVolts, r.temperatureC, r.baroValid);
    if (rtcSilentWakes >= SLEEP_SILENT_LIMIT) {
        uint16_t esc = rtcDutySec * 2;
        if (esc > SLEEP_DUTY_MAX_S) esc = SLEEP_DUTY_MAX_S;
        if (esc > d) d = esc;
    }
    rtcDutySec = d;
    enterDeepSleep(rtcDutySec);                            // no return
}

// ---- node id persistence ----
void loadNodeId() {
    prefs.begin("windnode", true);
    nodeId = prefs.getUChar("nodeid", DEFAULT_NODE_ID);
    prefs.end();
    if (nodeId < 1 || nodeId > MAX_NODE_ID) nodeId = DEFAULT_NODE_ID;
}
void saveNodeId() {
    prefs.begin("windnode", false);
    prefs.putUChar("nodeid", nodeId);
    prefs.end();
    Serial.printf("[UI] node id saved: %d\n", nodeId);
}

// ---- display helpers ----
void drawMain() {
    if (!displayOn || !screen) return;
    int battPct = (int)power.getBatteryPercentage(); if (battPct < 0) battPct = 0;
    screen->drawNode(nodeId, battPct, -999, current.windSpeed,
                     (int)(current.windDir + 0.5f), current.gpsValid);
}
void wakeDisplay() {
    if (!screen) return;
    if (!displayOn) { screen->powerOn(); displayOn = true; }
    lastActivity = millis();
    editMode ? screen->drawNodeId(nodeId) : drawMain();
}
void sleepDisplay() {
    if (screen && displayOn) { screen->powerOff(); displayOn = false; }
}

// ---- button ----
void onShortPress() {
    lastActivity = millis();
    if (!displayOn) { wakeDisplay(); return; }        // asleep -> just wake
    if (editMode) { nodeId = (nodeId % MAX_NODE_ID) + 1; editLastMs = millis(); if (screen) screen->drawNodeId(nodeId); }
}
void onLongPress() {
    lastActivity = millis();
    if (!displayOn) { wakeDisplay(); return; }
    if (!editMode) { editMode = true; editLastMs = millis(); if (screen) screen->drawNodeId(nodeId); }
    else           { saveNodeId(); editMode = false; drawMain(); }
}
void pollButton() {
    int level = digitalRead(BUTTON_PIN);              // LOW = pressed
    if (level == LOW && btnPrev == HIGH) { pressStart = millis(); longFired = false; }
    if (level == LOW && !longFired && millis() - pressStart >= LONG_PRESS_MS) {
        onLongPress(); longFired = true;
    }
    if (level == HIGH && btnPrev == LOW && !longFired) onShortPress();
    btnPrev = level;
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
    Serial.begin(115200);

    // What kind of boot is this? Deep sleep ends in a reboot, so the wake
    // cause is the FIRST thing to look at -- it decides the whole boot path.
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    bool timerWake  = (cause == ESP_SLEEP_WAKEUP_TIMER);
    bool buttonWake = (cause == ESP_SLEEP_WAKEUP_EXT0);

    // Why did the chip reset? A deep-sleep wake or a deliberate power-on /
    // reset-button press is normal; a watchdog, panic, brownout or
    // esp_restart() means something went wrong while unattended.
    esp_reset_reason_t why = esp_reset_reason();
    bool crashed = isUnexpectedReset(why);
    if (rtcMagic != RTC_STATE_MAGIC || why == ESP_RST_POWERON || why == ESP_RST_EXT)
        rtcStateDefaults();                       // fresh start: forget everything
    if (crashed) {
        if (rtcCrashCount < 0xFFFF) rtcCrashCount++;
        rtcLastCrash = (uint8_t)why;
        rtcResetFlagTx = RESET_FLAG_PACKETS;
    }
    armWatchdog();

    // A node that was asleep and crashed goes straight back to its check-in
    // cycle, exactly like a timer wake. Before, it came up fully awake (GPS,
    // screen, constant RX) and never slept again if no beacon was heard.
    quickWake = rtcSleepMode && (timerWake || crashed);

    delay(quickWake ? 50 : 300);          // quick wakes skip the settle delay
    Serial.printf("\n=== Wind Node booting (%s) ===\n",
                  quickWake ? (timerWake ? "timer wake" : "recovering asleep")
                            : buttonWake ? "button wake" : "cold boot");
    Serial.printf("[boot] reset reason: %s", resetReasonName(why));
    if (rtcCrashCount)
        Serial.printf("  (unexpected resets since power-up: %u, last: %s)",
                      rtcCrashCount, resetReasonName(rtcLastCrash));
    Serial.println();

    WiFi.mode(WIFI_OFF); btStop();                     // radios we don't use -> off
    setCpuFrequencyMhz(80);                            // lower CPU clock (battery)

    Wire.begin(I2C_SDA, I2C_SCL);
    randomSeed(esp_random());
    pinMode(BUTTON_PIN, INPUT_PULLUP);

    loadNodeId();
    Serial.printf("Node ID: %d\n", nodeId);

    power.init();
    if (!quickWake) power.printPowerOffReason();   // why the PMU last cut power

    // The PMU stays powered through ESP32 resets and keeps its charge-enable
    // bit, but our record of it (rtcChargeAllowed) resets to "allowed" on a
    // power-on or reset-button boot. The policy only writes the PMU when the
    // two differ, so a mismatch could leave charging off for good. Make the PMU
    // match our record now; the policy then corrects it from real readings.
    {
        int pmuCharge = power.getChargeEnable();
        if (pmuCharge >= 0 && (pmuCharge == 1) != rtcChargeAllowed) {
            Serial.printf("[charge] PMU had charging %s, firmware expected %s -- syncing\n",
                          pmuCharge ? "ON" : "OFF", rtcChargeAllowed ? "ON" : "OFF");
            power.setChargeEnable(rtcChargeAllowed);
        }
    }

    // A brownout means the battery sagged under load (typically the radio in
    // the cold). Booting straight back into a transmit just browns out again,
    // in a loop that never sleeps. Rest first: sleep the maximum duty with the
    // radio untouched, and try again when the cell has recovered a little.
    if (why == ESP_RST_BROWNOUT) {
        float v = power.getBatteryVoltage();
        if (rtcSleepMode || (v > 0 && v < 3.6f)) {
            Serial.printf("[boot] brownout (battery %.2f V) -- resting %u s before using the radio\n",
                          v, (unsigned)SLEEP_DUTY_MAX_S);
            radio.begin();                         // only so enterDeepSleep can put the
                                                   // SX1276 to sleep; no transmit
            enterDeepSleep(SLEEP_DUTY_MAX_S, /*gpsAllowed=*/false);   // no return
        }
    }

    // Restore the GPS fix cached before sleep -- the single biggest power win
    // of the RTC state. power.init() switched the rail on; turn it straight
    // back off unless the GPS is still hunting or settling (see GPS section).
    gpsRailOn = true;
    if (rtcGpsFix) {
        gpsFixCached = true; cachedLat = rtcLat; cachedLon = rtcLon;
    }
    if (!quickWake && power.gpsBackupWasOn == 0)
        Serial.println(F("[GPS] backup supply was off -- turned on (faster fixes after power-down)"));
    gpsRail(gpsShouldRun(power.getBatteryVoltage()));

    // ---- QUICK WAKE: no screen, no boot animation, no GPS re-init ----------
    // The CORIOLIS intro is ~1.6 s of full-brightness OLED. Fine once on a
    // cold boot; replayed every 20 s it would be a strobing beacon downrange
    // AND a meaningful chunk of the wake-window power budget. On a timer wake
    // the screen simply never comes on.
    if (quickWake) {
        baroOk = baro.init();
        noteAttinyWakeSeq();     // reference sample for the stalled-ATtiny check
        // A radio that fails to start (supply dip in the cold, SPI glitch) used
        // to leave the node silent forever while everything else, including
        // the watchdog, looked healthy. Retry once, and if it still fails,
        // sleep and try again on the next wake instead of listening deaf.
        if (!startRadio(2)) {
            Serial.println(F("[LoRa] radio won't start -- sleeping, will retry next wake"));
            enterDeepSleep(rtcDutySec);            // no return
        }
        sleepCheckIn();          // returns ONLY if the base wants us awake...

        // ...in which case finish becoming a normal awake node:
        screen = ScreenFactory::create();
        if (screen) screen->begin();
        gpsRail(gpsShouldRun(power.getBatteryVoltage()));
        lastActivity = millis();
        Serial.println(F("=== running (woken by base) ===\n"));
        return;
    }

    // ---- COLD BOOT / BUTTON WAKE: the full experience -----------------------
    if (buttonWake && rtcSleepMode) {
        // A human pressed the button on a sleeping node: stay awake long
        // enough to be looked at, even though the fleet is in sleep mode.
        // When the grace period ends, loop() puts it back to sleep if the base
        // isn't around to do it (see the button-grace check there).
        buttonGrace = true;
        buttonWakeMs = millis();
        Serial.println(F("[sleep] button wake -- ignoring sleep cmds for 60 s"));
    }

    screen = ScreenFactory::create();
    if (screen) screen->begin();
    baroOk = baro.init();
#ifdef USE_TSL2591
    light.begin();
#endif

    Wire.beginTransmission(ATTINY_ADDR);
    Serial.println(Wire.endTransmission() == 0 ? F("[ATtiny] found") : F("[ATtiny] NOT found"));

    if (!startRadio(3))
        Serial.println(F("[LoRa] radio won't start -- will keep retrying from loop()"));
    lastRadioRetryMs = millis();

    lastActivity = millis();
    Serial.println(F("=== running ===\n"));
}

// ============================================================================
// USB-SERIAL COMMANDS
// ============================================================================
// "attiny-flash" then an Intel HEX file updates the ATtiny85 wind sensor over
// I2C (needs the bootloader, see attiny85_bootloader/README.md). Send it with
// tools/attiny_i2c_flash.py or paste it into a serial terminal.
static void serviceSerial() {
    static String line;
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c != '\r' && c != '\n') {
            if (line.length() < 40) line += c;
            continue;
        }
        line.trim();
        if (line.length() && attiny::attinySerialUpdate(line, Serial)) {
            rtcNackRun = 0;                  // the sketch was offline on purpose
            lastActivity = millis();
        }
        line = "";
    }
}

// ============================================================================
// LOOP
// ============================================================================
void loop() {
    feedWatchdog();

    // ---- 0) radio health: keep retrying a radio that failed to start ----
    if (!radio.isReady() && (uint32_t)(millis() - lastRadioRetryMs) >= RADIO_RETRY_MS) {
        lastRadioRetryMs = millis();
        Serial.println(F("[LoRa] retrying radio start"));
        startRadio(1);
    }

    // ---- 0b) button grace over on a deployed node with no base in sight ----
    // Before, the grace period only paused incoming sleep commands. With the
    // base off, nothing would ever send one, so one button press left an
    // unattended node awake until its battery died.
    // While the node-ID editor is open the decision is only postponed, not
    // dropped: checking once and clearing the flag left a node that was in the
    // editor at the 60 s mark awake for good.
    if (buttonGrace && !inButtonGrace() && !editMode) {
        buttonGrace = false;
        bool baseHeard = synced && (uint32_t)(millis() - lastBeaconAnyMs) < 3UL * cycleMs;
        if (rtcSleepMode && !baseHeard) {
            Serial.println(F("[sleep] button grace over, no base -- back to sleep"));
            enterDeepSleep(rtcDutySec);            // no return
        }
    }

    // ---- 0c) serial commands (attiny-flash) ----
    serviceSerial();

    // ---- 0d) note each new ATtiny publish and when it appeared ----
    pollWindSeconds();

    // At most one line a minute, and only when ATtiny reads failed (serial
    // output costs packets on this hardware, so no per-failure lines).
    static uint32_t lastI2cNote = 0, lastI2cFails = 0;
    if ((uint32_t)(millis() - lastI2cNote) >= 60000UL) {
        lastI2cNote = millis();
        uint32_t tot = attinySoftFail[SI2C_BUS_BUSY] + attinySoftFail[SI2C_NACK] + attinySoftFail[SI2C_STRETCH];
        if (tot != lastI2cFails) {
            Serial.printf("[i2c] ATtiny read failures so far: %lu busy, %lu nack, %lu stuck clock\n",
                          (unsigned long)attinySoftFail[SI2C_BUS_BUSY], (unsigned long)attinySoftFail[SI2C_NACK],
                          (unsigned long)attinySoftFail[SI2C_STRETCH]);
            lastI2cFails = tot;
        }
    }

    // ---- 1) beacon sync ----
    BeaconPacket b;
    uint32_t bRx = 0;
    if (radio.pollBeacon(b, &bRx)) {
        beaconLocalMs = millis(); lastBeaconAnyMs = millis();
        beaconRxMs = bRx; beaconSeqLow = (uint8_t)b.seq; beaconRef = true;
        slotMs = b.slot_ms; cycleMs = b.cycle_ms; maxSlot = b.max_slot;
        nodeMask = b.node_mask;                    // v4 compact slot map
        mySlot   = beaconSlotOf(nodeMask, nodeId); // our rank-based slot (0 = not scheduled)
        synced = true; txThisCycle = false;
        // The base re-anchors its cycle on each beacon it actually sends, so a
        // base that was busy can send a beacon late. If we already sent this
        // cycle's reading on the predicted time (flywheel) and the late beacon
        // turns up afterwards, don't send a second one into the shifted cycle.
        // "This cycle" = the beacon came less than half a cycle after the start
        // we predicted for the cycle we flywheel-transmitted in.
        if (flywheelEver && (uint32_t)(beaconLocalMs - lastFlywheelCycle) < cycleMs / 2) {
            txThisCycle = true; txCycleStart = beaconLocalMs;
        }
        rtcCycleMs = b.cycle_ms;               // keep the wake listen window sized

        // Sleep command from the base. We don't sleep HERE -- we set a flag so
        // the very next slot transmission carries FLAG_SLEEP_ACK, and sleep
        // right after that TX completes. Ack-then-sleep, always in that order:
        // the base needs to hear the confirmation to show "N nodes acked".
        //
        // v5: we sleep if EITHER the fleet-wide flag is set OR our own bit is set
        // in the beacon's per-node sleep_mask. The two are independent overrides;
        // a per-node command sleeps us even while the rest of the fleet is awake.
        bool sleepMe = (b.flags & BFLAG_SLEEP_CMD) || ((b.sleep_mask >> nodeId) & 1u);
        if (sleepMe && !inButtonGrace()) {
            pendingSleepAck = true;
        } else if (!sleepMe) {
            pendingSleepAck = false;           // base changed its mind pre-TX
            rtcSleepMode = false;
        }
    }

    // ---- 2) transmit scheduling ----
    if (synced) {
        // v4: our slot is our RANK in the beacon's node_mask, not our raw id.
        // mySlot == 0 means the base hasn't scheduled us yet (it hasn't heard us
        // since we (re)joined) -- fall through to the jitter path so it adds us.
        uint32_t myOffset = (uint32_t)mySlot * slotMs;
        bool fits = (mySlot >= 1) && (myOffset + slotMs <= cycleMs);
        if (fits) {
            // Which cycle are we in, counted from the last beacon we heard?
            // k = 0: that beacon's own cycle (the old behaviour). k >= 1: a cycle
            // whose beacon we missed; transmit at the predicted slot time
            // (see FLYWHEEL_CYCLES above).
            uint32_t since     = millis() - beaconLocalMs;
            uint32_t k         = cycleMs ? since / cycleMs : 0;
            uint32_t intoCycle = since - k * cycleMs;
            uint32_t cycStart  = beaconLocalMs + k * cycleMs;
            bool due = (k == 0) ? (intoCycle >= myOffset)
                                : (k <= FLYWHEEL_CYCLES && intoCycle >= myOffset &&
                                   intoCycle < myOffset + FLYWHEEL_START_MS);
            bool sentThisCycle = txThisCycle && txCycleStart == cycStart;
            if (due && !sentThisCycle) {
                NodeReading r = sendReading(pendingSleepAck);
                txThisCycle = true;
                txCycleStart = cycStart;
                if (k > 0) {
                    flywheelTx++; lastFlywheelCycle = cycStart; flywheelEver = true;
                    Serial.printf("[TDMA] beacon missed: sent in the predicted slot (%lu cycle(s) since the last beacon, %lu so far)\n",
                                  (unsigned long)k, (unsigned long)flywheelTx);
                }
                printReading(r);
                if (pendingSleepAck) {          // ack sent -> commit to sleep
                    enterSleepMode();
                    enterDeepSleep(nextDuty(r));  // no return
                }
            }
        } else {
            // not yet in the schedule -> jitter in so the base hears us and adds
            // our bit to node_mask; next beacon we get a real slot.
            if (millis() - lastAutoTx > (uint32_t)cycleMs + random(0, 400)) {
                NodeReading r = sendReading(pendingSleepAck); lastAutoTx = millis();
                if (pendingSleepAck) {
                    enterSleepMode();
                    enterDeepSleep(nextDuty(r));  // no return
                }
            }
        }
        if (millis() - lastBeaconAnyMs > 3UL * cycleMs) synced = false;   // lost base
    } else {
        // ---- autonomous fallback (no beacon heard) ----
        if (millis() - lastAutoTx > AUTO_TX_MS + (uint32_t)random(0, AUTO_JITTER_MS)) {
            NodeReading r = sendReading(false); lastAutoTx = millis();
            printReading(r);
        }
    }

    // ---- 3) GPS: keep at it until the position has settled, then power down ----
    serviceGps();
    static uint32_t lastGpsPlan = 0, lastGpsNote = 0;
    if ((uint32_t)(millis() - lastGpsPlan) >= 5000UL) {      // rail on/off decision
        lastGpsPlan = millis();
        gpsRail(gpsShouldRun(current.batteryVolts));
    }
    // One line a minute while it is still searching (serial output costs
    // packets on this hardware, so nothing per fix attempt).
    if (gpsRailOn && !rtcGpsSettled && (uint32_t)(millis() - lastGpsNote) >= 60000UL) {
        lastGpsNote = millis();
        Serial.printf("[GPS] %s: %d in view, %d used, HDOP %.1f, %lu bytes (%lu ok / %lu bad sentences) at %lu baud\n",
                      rtcGpsFix ? "settling" : "searching", gps.satsInView(), gps.satsUsed(), gps.hdop(),
                      (unsigned long)gps.chars(), (unsigned long)gps.goodSentences(),
                      (unsigned long)gps.badSentences(), (unsigned long)gps.baud());
    }

    // ---- 4) button + display ----
    pollButton();
    if (editMode && millis() - editLastMs > EDIT_TIMEOUT_MS) { saveNodeId(); editMode = false; drawMain(); }
    if (displayOn && !editMode && millis() - lastActivity > DISPLAY_TIMEOUT_MS) sleepDisplay();
    if (displayOn && !editMode && millis() - lastDraw > 500) { lastDraw = millis(); drawMain(); }
}
