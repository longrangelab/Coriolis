#ifndef POWER_H
#define POWER_H

/**
 * Power / PMU  --  T-Beam v1.2 (AXP2101) and v1.1 (AXP192)
 * =======================================================
 * Auto-detects the chip (AXP2101 first, then AXP192). Enables the battery ADC
 * (the missing step that made v1.2 read 0 V) and the GPS + LoRa rails.
 *
 * Adds gpsPower(on/off): lets a stationary node power the GPS DOWN after it has
 * a fix (GPS draws ~25-40 mA continuously -- a big battery saver for a fixed
 * meter that only needs its position once).
 *
 *   v1.2 (AXP2101): ALDO2 = LoRa, ALDO3 = GPS, DCDC1 = ESP32
 *   v1.1 (AXP192) : LDO2  = LoRa, LDO3  = GPS
 */

#include <Arduino.h>
#include <XPowersLib.h>
#include <Wire.h>

class PowerManagement {
public:
    virtual bool  init() = 0;
    virtual float getBatteryPercentage() = 0;   // 0..100, or -1
    virtual float getBatteryVoltage() = 0;      // volts, or -1
    virtual void  gpsPower(bool on) = 0;
};

class AXPManagement : public PowerManagement {
private:
    XPowersLibInterface *power   = nullptr;
    XPowersAXP2101      *axp2101 = nullptr;
    XPowersAXP192       *axp192  = nullptr;
    uint8_t i2c_sda, i2c_scl;
public:
    // GPS backup supply state found at init(): 1 = already on, 0 = was off
    // (init() turned it on), -1 = not an AXP2101 / not known.
    int8_t gpsBackupWasOn = -1;
private:

    static int percentFromVolts(float v) {
        if (v <= 0) return -1;
        int p = (int)((v - 3.30f) / (4.20f - 3.30f) * 100.0f + 0.5f);
        if (p < 0) p = 0; if (p > 100) p = 100;
        return p;
    }

public:
    AXPManagement(uint8_t sda = 21, uint8_t scl = 22) : i2c_sda(sda), i2c_scl(scl) {}

    bool init() override {
        // ---- AXP2101 (v1.2) ----
        axp2101 = new XPowersAXP2101(Wire, i2c_sda, i2c_scl);
        if (axp2101->init()) {
            power = axp2101;
            axp2101->enableBattDetection();
            axp2101->enableBattVoltageMeasure();       // fixes 0 V bug
            axp2101->setALDO2Voltage(3300); axp2101->enableALDO2();   // LoRa
            axp2101->setALDO3Voltage(3300); axp2101->enableALDO3();   // GPS
            // GPS backup supply (VBACKUP -> the module's V_BCKP pin; LilyGO's
            // own T-Beam v1.2 setup turns it on as "GNSS RTC power"). It keeps
            // the module's clock, almanac, ephemeris and last position alive
            // while the main GPS rail is off, so the next power-up is a hot or
            // warm start (seconds) instead of a cold one (30 s to minutes).
            // Without it, every rail-off (deep sleep, a settled fix) threw all
            // of that away. Draws microamps.
            gpsBackupWasOn = axp2101->isEnableButtonBatteryCharge() ? 1 : 0;
            axp2101->setButtonBatteryChargeVoltage(3300);
            axp2101->enableButtonBatteryCharge();
            Serial.println(F("Tbeam: AXP2101 PMU init (v1.2)"));
            return true;
        }
        delete axp2101; axp2101 = nullptr;

        // ---- AXP192 (v1.1) ----
        axp192 = new XPowersAXP192(Wire, i2c_sda, i2c_scl);
        if (axp192->init()) {
            power = axp192;
            axp192->enableBattDetection();
            axp192->enableBattVoltageMeasure();
            axp192->setLDO2Voltage(3300); axp192->enableLDO2();       // LoRa
            axp192->setLDO3Voltage(3300); axp192->enableLDO3();       // GPS
            Serial.println(F("Tbeam: AXP192 PMU init (v1.1)"));
            return true;
        }
        delete axp192; axp192 = nullptr;

        Serial.println(F("Tbeam: no AXP PMU found"));
        return false;
    }

    // Power the GPS rail on/off (battery saver for stationary nodes).
    void gpsPower(bool on) override {
        if (axp2101) { on ? axp2101->enableALDO3() : axp2101->disableALDO3(); }
        else if (axp192) { on ? axp192->enableLDO3() : axp192->disableLDO3(); }
    }

    // Enable or disable BATTERY CHARGING at the PMU. Returns true if a PMU was
    // present and the call was issued. Used by the node's cold-charge cutoff:
    // charging a sub-freezing Li-ion cell plates lithium and permanently damages
    // it, so the node disables charge when it's too cold (or the temperature is
    // unreadable -- fail-safe) and re-enables once it warms. Harmless on the
    // receiver, which never calls it.
    //
    // Method names confirmed from XPowersLib source (github/lewisxhe/XPowersLib):
    //   AXP2101: enableCellbatteryCharge() / disableCellbatteryCharge()
    //            -> XPOWERS_AXP2101_CHARGE_GAUGE_WDT_CTRL reg 0x18, bit 1
    //   AXP192:  enableCharge() / disableCharge()
    //            -> charge control register 0x33, bit 7
    // If AXP192 fails to compile, verify in your installed XPowersAXP192.tpp.
    //
    // Returns true only if the PMU's charge-enable bit READS BACK as requested,
    // so a write lost to an I2C glitch is retried on the next cycle instead of
    // being recorded as done.
    bool setChargeEnable(bool on) {
        if (axp2101) {
            if (on) axp2101->enableCellbatteryCharge();
            else    axp2101->disableCellbatteryCharge();
        } else if (axp192) {
            if (on) axp192->enableCharge();
            else    axp192->disableCharge();
        } else {
            return false;                              // no PMU -> nothing to do
        }
        int state = getChargeEnable();
        return state >= 0 && (state == 1) == on;
    }

    // Charge-enable bit as the PMU has it now: 1 = enabled, 0 = disabled,
    // -1 = no PMU or the read failed.
    int getChargeEnable() {
        if (axp2101) {
            int v = axp2101->readRegister(0x18);       // bit 1: cell charge enable
            return (v < 0) ? -1 : ((v >> 1) & 1);
        }
        if (axp192) {
            int v = axp192->readRegister(0x33);        // bit 7: charge enable
            return (v < 0) ? -1 : ((v >> 7) & 1);
        }
        return -1;
    }

    // Print why the PMU last powered the board OFF and what turned it back ON.
    // The AXP2101 latches these in registers 0x20/0x21, so after a field node
    // is found dead and powered back up, the serial log names the cause
    // (over-temperature, VBUS over-voltage from a solar panel, VSYS/DCDC
    // under-voltage, a long press...). AXP192 has no equivalent; prints nothing.
    void printPowerOffReason() {
        if (!axp2101) return;
        int on  = axp2101->readRegister(0x20);
        int off = axp2101->readRegister(0x21);
        Serial.printf("[pmu] power-on src 0x%02X, last power-off src 0x%02X:", on & 0xFF, off & 0xFF);
        if (off <= 0) { Serial.println(F(" none recorded")); return; }
        if (axp2101->isOverTemperatureOffSource())  Serial.print(F(" PMU-over-temperature"));
        if (axp2101->isDcOverVoltageOffSource())    Serial.print(F(" DCDC-over-voltage"));
        if (axp2101->isDcUnderVoltageOffSource())   Serial.print(F(" DCDC-under-voltage"));
        if (axp2101->isVbusOverVoltageOffSource())  Serial.print(F(" VBUS-over-voltage(solar?)"));
        if (axp2101->isVsysUnderVoltageOffSource()) Serial.print(F(" VSYS-under-voltage(battery)"));
        if (axp2101->isPwronAlwaysLowOffSource())   Serial.print(F(" PWRON-held-low"));
        if (axp2101->isSwConfigOffSource())         Serial.print(F(" software-shutdown"));
        if (axp2101->isPwrSourcePullDown())         Serial.print(F(" power-key-long-press"));
        Serial.println();
    }

    float getBatteryVoltage() override {
        if (!power) return -1.0f;
        uint16_t mv = power->getBattVoltage();
        return (mv > 100) ? mv / 1000.0f : -1.0f;
    }

    float getBatteryPercentage() override {
        if (!power) return -1.0f;
        if (axp2101) {
            int p = axp2101->getBatteryPercent();
            if (p >= 0) return (float)p;
        }
        return (float)percentFromVolts(getBatteryVoltage());
    }

    ~AXPManagement() { if (power) delete power; }
};

#endif // POWER_H
