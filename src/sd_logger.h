#pragma once
#include <Arduino.h>
#include "battery.h"
#include "gnss.h"
#include "lora_scanner.h"

struct SdState {
    bool cardInsertedPin = false;
    bool mounted = false;
    uint8_t cardType = 0;
    uint32_t cardSizeMb = 0;
    char logPath[24] = "";
    uint32_t packetsLogged = 0;
    uint32_t eventsLogged = 0;
    uint32_t writeErrors = 0;
    char lastError[48] = "";
};

class SdLogger {
public:
    bool begin();
    bool remount();

    bool logPacket(const LoRaPacket& pkt, const LoRaPreset& preset,
                   const GnssState& gnss, const BatteryState& bat);
    bool logEvent(const char* proto, const char* eventType, const char* nodeId,
                  const char* freqMhz, const char* sf, const char* bw, bool netPublic,
                  int16_t rssi, const GnssState& gnss, const BatteryState& bat,
                  const char* noteHex = "");

    void printReport(Stream& out) const;
    void listLogs(Stream& out) const;
    void dumpCurrentLog(Stream& out) const;

    const SdState& state() const { return _state; }
    const char* cardTypeStr() const;

private:
    bool openOrCreateSessionFile();
    bool appendRow(const char* row);
    SdState _state;
};
