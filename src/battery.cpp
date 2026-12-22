#include "battery.h"
#include <Wire.h>
#include <SparkFunBQ27441.h>

static constexpr uint16_t WIO_BATTERY_CAPACITY_MAH = 650;

void BatteryMonitor::scanI2C() {
    _scan.wire0Count = 0;
    _scan.wire1Count = 0;

    Wire.begin();
    Wire.setClock(100000);
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0 && _scan.wire0Count < 16) {
            _scan.wire0Addrs[_scan.wire0Count++] = addr;
        }
    }

#if !ROLE
    Wire1.begin();
    Wire1.setClock(100000);
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        Wire1.beginTransmission(addr);
        if (Wire1.endTransmission() == 0 && _scan.wire1Count < 16) {
            _scan.wire1Addrs[_scan.wire1Count++] = addr;
        }
    }
#endif
}

bool BatteryMonitor::begin() {
    scanI2C();

    // Check if BQ27441 is present at 0x55 on Wire before calling lipo.begin()
    bool hasBq = false;
    for (uint8_t i = 0; i < _scan.wire0Count; ++i) {
        if (_scan.wire0Addrs[i] == BQ72441_I2C_ADDRESS) {
            hasBq = true;
            break;
        }
    }

    if (!hasBq) {
        _state.detected = false;
        return false;
    }

    if (!lipo.begin()) {
        _state.detected = false;
        return false;
    }

    _state.detected = true;

    // Only write capacity if design capacity isn't already configured to 650mAh,
    // avoiding unnecessary gauge reset on every boot.
    uint16_t designCap = lipo.capacity(DESIGN);
    if (designCap != WIO_BATTERY_CAPACITY_MAH) {
        lipo.setCapacity(WIO_BATTERY_CAPACITY_MAH);
        delay(50);
    }

    update();
    return true;
}

void BatteryMonitor::update() {
    if (!_state.detected) return;

    _state.soc = lipo.soc();
    _state.voltageMv = lipo.voltage();
    _state.currentMa = lipo.current(AVG);
    _state.fullCapMah = lipo.capacity(FULL);
    _state.remainCapMah = lipo.capacity(REMAIN);
    _state.designCapMah = lipo.capacity(DESIGN);
    _state.powerMw = lipo.power();
    _state.soh = lipo.soh();

    // BQ27441 temperature(INTERNAL_TEMP) returns 0.1 Kelvin
    uint16_t rawTemp = lipo.temperature(INTERNAL_TEMP);
    _state.tempC = (rawTemp / 10.0f) - 273.15f;

    _state.isFull = lipo.fcFlag();
    _state.isDischarging = lipo.dsgFlag() || (_state.currentMa < -10);
    _state.isCharging = (_state.currentMa > 10) || (lipo.chgFlag() && !_state.isFull && _state.currentMa >= 0);
    _state.lastUpdateMs = millis();
}

const char* BatteryMonitor::statusText() const {
    if (!_state.detected) return "NOT FOUND";
    if (_state.isFull || (_state.soc >= 100 && _state.currentMa >= -5 && _state.currentMa <= 15)) {
        return "FULL";
    }
    if (_state.currentMa > 10) return "CHARGING";
    if (_state.currentMa < -10) return "DISCHARGING";
    return "IDLE/USB";
}

void BatteryMonitor::printReport(Stream& out) const {
    out.println("=== I2C BUS SCAN ===");
    out.print("Wire (40-pin/Grove): ");
    if (_scan.wire0Count == 0) {
        out.println("none");
    } else {
        for (uint8_t i = 0; i < _scan.wire0Count; ++i) {
            out.printf("0x%02X ", _scan.wire0Addrs[i]);
        }
        out.println();
    }
    out.print("Wire1 (Internal):    ");
    if (_scan.wire1Count == 0) {
        out.println("none");
    } else {
        for (uint8_t i = 0; i < _scan.wire1Count; ++i) {
            out.printf("0x%02X ", _scan.wire1Addrs[i]);
        }
        out.println();
    }

    out.println("=== BATTERY (BQ27441-G1A @ 0x55) ===");
    if (!_state.detected) {
        out.println("Status: NOT DETECTED (check Battery Chassis seating/switch)");
        return;
    }
    out.printf("State:      %s\r\n", statusText());
    out.printf("Charge:     %u%%\r\n", _state.soc);
    out.printf("Voltage:    %u mV (%.3f V)\r\n", _state.voltageMv, _state.voltageMv / 1000.0f);
    out.printf("Current:    %d mA\r\n", _state.currentMa);
    out.printf("Power:      %d mW\r\n", _state.powerMw);
    out.printf("Capacity:   %u / %u mAh (design %u mAh)\r\n",
               _state.remainCapMah, _state.fullCapMah, _state.designCapMah);
    if (_state.currentMa < -5) {
        float hrs = static_cast<float>(_state.remainCapMah) / static_cast<float>(-_state.currentMa);
        float fullHrs = static_cast<float>(_state.fullCapMah) / static_cast<float>(-_state.currentMa);
        out.printf("Est. Life:  %.1f h left (%.1f h from full)\r\n", hrs, fullHrs);
    }
    out.printf("Health:     %u%%\r\n", _state.soh);
    out.printf("Temp:       %.1f C\r\n", _state.tempC);
}
