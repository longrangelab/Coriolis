#ifndef ENVIRONMENT_H
#define ENVIRONMENT_H

/**
 * Environment.h  --  barometric pressure/temperature (BMP180) + GPS
 * =================================================================
 * Self-contained: includes <Arduino.h> and every dependency it uses, so it
 * compiles on its own as a PlatformIO library header (lib/Environment/).
 *
 * Rule of thumb that bit you: ANY header under lib/ that references Serial,
 * PI, String, millis(), etc. must #include <Arduino.h> itself -- unlike a
 * .ino, library headers don't get the Arduino core for free.
 *
 * Provides:  BarometricSensor / BMP085Sensor   (temp in C+F, pressure Pa+inHg)
 *            GPS / GPSModule                    (coords + Haversine distance)
 */

#include <Arduino.h>                 // <-- the fix: defines Serial, PI, String...
#include <Wire.h>
#include <Adafruit_BMP085.h>
#include <TinyGPS++.h>
#include <HardwareSerial.h>
#include <math.h>

// ===========================================================================
// BAROMETRIC PRESSURE / TEMPERATURE  (BMP180, via Adafruit_BMP085 library)
// ===========================================================================
class BarometricSensor {
public:
    virtual bool  init() = 0;
    virtual float readTemperatureC() = 0;      // calibrated Celsius
    virtual float readPressurePa()   = 0;

    virtual float readTemperatureF() {          // imperial
        return (readTemperatureC() * 9.0f / 5.0f) + 32.0f;
    }
    virtual float readPressureInHg() {          // 1 inHg = 3386.389 Pa
        return readPressurePa() / 3386.389f;
    }
    virtual ~BarometricSensor() {}
};

class BMP085Sensor : public BarometricSensor {
private:
    Adafruit_BMP085 bmp;
    float scaleC;
    float offsetC;
public:
    // Default single-point offset: 78F -> 71F  (offsetC = -7F * 5/9)
    // NOTE: verify this against a real thermometer -- it feeds the solver.
    BMP085Sensor() : bmp(), scaleC(1.0f), offsetC(-3.8888889f) {}

    bool init() override {
        if (!bmp.begin()) {
            Serial.println(F("BMP085 init failed. Check wiring!"));
            return false;
        }
        Serial.println(F("BMP085 initialized."));
        return true;
    }

    float readTemperatureC() override {
        return (bmp.readTemperature() * scaleC) + offsetC;
    }
    float readPressurePa() override {
        return bmp.readPressure();
    }

    // ---- calibration helpers ----
    void setSinglePointOffsetF(float offsetF) { offsetC = offsetF * 5.0f / 9.0f; }
    void calibrateFromMeasuredF(float measuredF, float actualF) {
        setSinglePointOffsetF(actualF - measuredF);
    }
    void setCalibrationC(float s, float o) { scaleC = s; offsetC = o; }
    void resetCalibration() { scaleC = 1.0f; offsetC = 0.0f; }
    float getOffsetF() const { return offsetC * 9.0f / 5.0f; }
};

// ===========================================================================
// GPS  (NEO-6M/M8N via TinyGPS++)
// ===========================================================================
class GPS {
public:
    virtual void begin() = 0;
    virtual bool getCoordinates(double& latitude, double& longitude) = 0;
    virtual void displayInfo() = 0;

    // Great-circle distance in YARDS. Returns -1 on invalid (zero) coordinates.
    static double calculateDistance(double lat1, double lon1, double lat2, double lon2) {
        if (lat1 == 0 || lon1 == 0 || lat2 == 0 || lon2 == 0) return -1;
        const double EARTH_R_KM = 6371.0;
        double la1 = lat1 * PI / 180.0, lo1 = lon1 * PI / 180.0;
        double la2 = lat2 * PI / 180.0, lo2 = lon2 * PI / 180.0;
        double dlat = la2 - la1, dlon = lo2 - lo1;
        double a = sin(dlat / 2) * sin(dlat / 2) +
                   cos(la1) * cos(la2) * sin(dlon / 2) * sin(dlon / 2);
        double c = 2 * atan2(sqrt(a), sqrt(1 - a));
        return EARTH_R_KM * c * 1093.6;         // km -> yards
    }
};

// What linkCheck() says about the wire between the ESP32 and the GPS module.
enum GpsLink : uint8_t {
    GPS_LINK_OK = 0,     // bytes arriving and sentences decoding
    GPS_LINK_WAITING,    // not started, or quiet for less than the caller's limit
    GPS_LINK_SILENT,     // no byte at all for the caller's limit: power-cycle it
    GPS_LINK_REBAUD      // bytes but nothing decodes: switched to the next baud rate
};

#define GPS_GARBLED_MS  6000UL   // bytes with no good sentence this long -> other baud

class GPSModule : public GPS {
private:
    TinyGPSPlus     gps;
    // Satellites in view, from each constellation's GSV sentence (term 3).
    // Satellites USED come from GGA; in-view is what tells "indoors, no
    // signal" apart from "signal, still working on it".
    TinyGPSCustom   gsvGP, gsvGL, gsvGA, gsvGB, gsvBD;
    HardwareSerial& gpsSerial;
    int rxPin, txPin;
    bool     started    = false;
    uint32_t startMs    = 0;     // begin()/restart()
    uint32_t lastCharMs = 0;     // last time a byte arrived
    uint32_t lastGoodMs = 0;     // last time a sentence passed its checksum
    uint32_t seenChars  = 0, seenGood = 0;
    uint32_t startChars = 0;     // byte count at begin()/restart()
    uint32_t startGood  = 0;     // good-sentence count at begin()/restart()
    bool     gsvAsked   = false; // asked the module for GSV since (re)start
    uint8_t  baudIdx    = 0;
    static uint32_t baudAt(uint8_t i) {
        static const uint32_t b[3] = { 9600, 38400, 115200 };
        return b[i % 3];
    }
public:
    GPSModule(HardwareSerial& serial, int rx, int tx)
        : gsvGP(gps, "GPGSV", 3), gsvGL(gps, "GLGSV", 3), gsvGA(gps, "GAGSV", 3),
          gsvGB(gps, "GBGSV", 3), gsvBD(gps, "BDGSV", 3),
          gpsSerial(serial), rxPin(rx), txPin(tx) {}

    void begin() override {
        // Safe to call again (the node does on every wake that needs the GPS):
        // a running UART is left alone, only the link timers restart.
        if (started) { restart(); return; }
        // The ESP32's default UART RX buffer is 256 B. A GPS emits its NMEA
        // burst once per second -- typically 400-700 B arriving back-to-back.
        // Any loop stall longer than ~250 ms (a ballistic solve, a beacon, a
        // slow HTTP handler) overflowed the buffer and tore sentences in half;
        // torn sentences fail their checksum, so TinyGPS++ never saw a valid
        // fix even with perfect sky view. THIS -- not the antenna, not the
        // module -- is the mechanism behind HANDOFF_v4 section 8.
        // 1024 B holds a full burst through a multi-second stall.
        // Must be called BEFORE begin() to take effect.
        gpsSerial.setRxBufferSize(1024);
        gpsSerial.begin(baudAt(baudIdx), SERIAL_8N1, rxPin, txPin);
        started = true;
        restart();
    }

    // Call after the GPS rail was power-cycled: the module boots at its saved
    // baud rate (9600 on every T-Beam module), so start over from there.
    void restart() {
        if (started && baudIdx != 0) { baudIdx = 0; gpsSerial.updateBaudRate(baudAt(0)); }
        startMs = lastCharMs = lastGoodMs = millis();
        seenChars = startChars = gps.charsProcessed();
        seenGood  = startGood  = gps.passedChecksum();
        gsvAsked  = false;
    }

    bool     isStarted() const { return started; }
    uint32_t msSinceStart() const { return started ? millis() - startMs : 0; }
    uint32_t baud() const { return baudAt(baudIdx); }
    bool     heardSinceStart() const { return gps.charsProcessed() != startChars; }
    uint32_t chars() const { return gps.charsProcessed(); }
    uint32_t goodSentences() const { return gps.passedChecksum(); }
    uint32_t badSentences() const { return gps.failedChecksum(); }

    // Satellites used in the fix (GGA), or -1 if the module hasn't said lately.
    int satsUsed() {
        return (gps.satellites.isValid() && gps.satellites.age() < 5000)
               ? (int)gps.satellites.value() : -1;
    }
    // Horizontal dilution of precision of the current fix, or -1 if unknown.
    // Below ~2 is a good, well-spread set of satellites; above ~5 is poor.
    float hdop() {
        return (gps.hdop.isValid() && gps.hdop.age() < 5000) ? (float)gps.hdop.hdop() : -1.0f;
    }
    // Satellites in view across all constellations, or -1 if no GSV lately.
    int satsInView() {
        TinyGPSCustom* c[5] = { &gsvGP, &gsvGL, &gsvGA, &gsvGB, &gsvBD };
        int n = 0; bool any = false;
        for (uint8_t i = 0; i < 5; i++) {
            if (c[i]->isValid() && c[i]->age() < 5000) { n += atoi(c[i]->value()); any = true; }
        }
        return any ? n : -1;
    }

    // Is the module actually talking? Call right after drain()/getCoordinates()
    // so the counters are current. `silentMs` is how long a total silence may
    // last before the caller should power-cycle the module.
    //
    // Before this, nothing noticed a GPS that had stopped sending (wedged after
    // a brownout, a rail glitch, a module that came up at another baud rate):
    // TinyGPS++ simply never saw a sentence and the fix stayed "acquiring"
    // until someone power-cycled the board.
    GpsLink linkCheck(uint32_t silentMs) {
        if (!started) return GPS_LINK_WAITING;
        uint32_t now = millis();
        uint32_t c = gps.charsProcessed(), g = gps.passedChecksum();
        if (c != seenChars) { seenChars = c; lastCharMs = now; }
        if (g != seenGood)  { seenGood  = g; lastGoodMs = now; }
        if (!gsvAsked && g != startGood) { gsvAsked = true; askForGsv(); }
        if (now - lastCharMs >= silentMs) return GPS_LINK_SILENT;
        if (now - lastCharMs > 2000) return GPS_LINK_WAITING;        // quiet, not yet too long
        if (now - lastGoodMs >= GPS_GARBLED_MS) {
            // Bytes, but not one sentence with a good checksum in 6 s: we are
            // reading it at the wrong baud rate. Try the next one.
            baudIdx = (baudIdx + 1) % 3;
            gpsSerial.updateBaudRate(baudAt(baudIdx));
            lastGoodMs = now;                                        // full window for the new rate
            return GPS_LINK_REBAUD;
        }
        return GPS_LINK_OK;
    }

    // Turn on the GSV sentence (satellites in view, with signal strength).
    // The T-Beam's u-blox NEO-6M modules on the bench (2026-11-29) had been
    // saved with only RMC, GGA and GSA enabled, so nothing could tell "no
    // signal here" from "still working on it". UBX-CFG-MSG, current port,
    // rate 1; RAM only (nothing saved in the module), so it is sent again
    // after each (re)start, once the module is talking. A non-u-blox module
    // ignores it.
    void askForGsv() {
        static const uint8_t msg[11] = { 0xB5, 0x62, 0x06, 0x01, 0x03, 0x00,
                                         0xF0, 0x03, 0x01, 0x00, 0x00 };
        uint8_t m[11];
        memcpy(m, msg, sizeof m);
        uint8_t a = 0, b = 0;
        for (int i = 2; i < 9; i++) { a += m[i]; b += a; }
        m[9] = a; m[10] = b;
        gpsSerial.write(m, sizeof m);
    }

    // Feed recorded or synthetic NMEA straight to the parser (tests).
    void encode(char c) { gps.encode(c); }

    // A NEW position since the last call (each fix is handed out once), with
    // the quality the module reported alongside it: HDOP (99 if unknown) and
    // satellites used (-1 if unknown). Drains the UART first. False = no new
    // valid fix; the outputs are left untouched.
    bool newFix(double& lat, double& lon, float& hdopOut, int& satsOut) {
        drain();
        if (!gps.location.isUpdated()) return false;
        bool valid = gps.location.isValid() && gps.location.age() < 2000;
        double la = gps.location.lat(), lo = gps.location.lng();   // clears isUpdated
        if (!valid || la == 0 || lo == 0) return false;
        lat = la; lon = lo;
        hdopOut = (gps.hdop.isValid() && gps.hdop.age() < 2000) ? (float)gps.hdop.hdop() : 99.0f;
        satsOut = (gps.satellites.isValid() && gps.satellites.age() < 2000)
                  ? (int)gps.satellites.value() : -1;
        return true;
    }

    // Drain the ENTIRE UART buffer, then report whether a fresh fix exists.
    //
    // The old version returned as soon as gps.encode() completed ONE sentence,
    // leaving the rest of the burst rotting in the buffer -- so each call
    // processed one sentence while ~5 arrived, the backlog compounded, and the
    // overflow above was guaranteed even without loop stalls. Draining fully
    // costs microseconds and makes the 1 Hz call rate (GPS_MS) sufficient.
    //
    // Return contract (slightly stronger than before, compatible with every
    // existing caller): true = lat/lon were written from a VALID fix no older
    // than 10 s. False = outputs untouched -- callers keep their last values,
    // exactly as they already assume. The age check matters for the receiver:
    // location.isValid() stays true forever after the first fix, even if the
    // antenna is unplugged; age() is what says the data is still real.
    bool getCoordinates(double& latitude, double& longitude) override {
        while (gpsSerial.available() > 0)
            gps.encode(gpsSerial.read());
        if (gps.location.isValid() && gps.location.age() < 10000) {
            latitude  = gps.location.lat();
            longitude = gps.location.lng();
            return true;
        }
        return false;
    }

    // Read whatever the GPS has sent so far. Called every loop pass so each
    // sentence is decoded within a few ms of arriving, which is what makes
    // the UTC time below usable (getCoordinates() alone runs once a second).
    void drain() {
        while (gpsSerial.available() > 0)
            gps.encode(gpsSerial.read());
    }

    // UTC now, as ms since 1970, from the last GPS time sentence plus the
    // time since it was decoded. Good to roughly the GPS module's NMEA output
    // delay (typically 0.1-0.3 s; the PPS pin would be needed for better).
    // False until the GPS has a valid date and time from the last 3 s.
    bool utcUnixMs(double& unixMs) {
        if (!gps.time.isValid() || !gps.date.isValid()) return false;
        if (gps.time.age() > 3000 || gps.date.year() < 2020) return false;
        // days from 1970-01-01 (Howard Hinnant's days_from_civil)
        int y = gps.date.year(), m = gps.date.month(), d = gps.date.day();
        y -= m <= 2;
        long era = (y >= 0 ? y : y - 399) / 400;
        long yoe = y - era * 400;
        long doy = (153L * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
        long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
        long days = era * 146097L + doe - 719468L;
        double ms = (double)days * 86400000.0
                  + gps.time.hour() * 3600000.0 + gps.time.minute() * 60000.0
                  + gps.time.second() * 1000.0 + gps.time.centisecond() * 10.0;
        unixMs = ms + gps.time.age();
        return true;
    }

    void displayInfo() override {
        Serial.print(F("Location: "));
        if (gps.location.isValid()) {
            Serial.print(gps.location.lat(), 6);
            Serial.print(F(","));
            Serial.print(gps.location.lng(), 6);
        } else {
            Serial.print(F("INVALID"));
        }
        Serial.println();
    }
};

#endif // ENVIRONMENT_H
