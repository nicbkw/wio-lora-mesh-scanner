#pragma once
#include <Arduino.h>

struct BatteryState {
    bool detected = false;
    uint16_t soc = 0;            // State of charge (%)
    uint16_t voltageMv = 0;      // Voltage (mV)
    int16_t currentMa = 0;       // Average current (mA), + charging / - discharging
    uint16_t fullCapMah = 0;     // Full charge capacity (mAh)
    uint16_t remainCapMah = 0;   // Remaining capacity (mAh)
    uint16_t designCapMah = 0;   // Design capacity (mAh)
    int16_t powerMw = 0;         // Average power (mW)
    uint16_t soh = 0;            // State of health (%)
    float tempC = 0.0f;          // Internal/battery temperature (C)
    bool isFull = false;
    bool isDischarging = false;
    bool isCharging = false;
    uint32_t lastUpdateMs = 0;
};

struct I2CScanResult {
    uint8_t wire0Addrs[16];
    uint8_t wire0Count = 0;
    uint8_t wire1Addrs[16];
    uint8_t wire1Count = 0;
};

class BatteryMonitor {
public:
    bool begin();
    void update();
    const BatteryState& state() const { return _state; }
    const I2CScanResult& i2cScan() const { return _scan; }
    void printReport(Stream& out) const;
    const char* statusText() const;

private:
    void scanI2C();
    BatteryState _state;
    I2CScanResult _scan;
};
