#pragma once
#include <Arduino.h>
#include <SoftwareSerial.h>

struct GnssState {
    bool detected = false;
    uint32_t baud = 0;
    uint32_t bytesRx = 0;
    uint32_t nmeaCount = 0;
    bool hasFix = false;
    uint8_t fixQuality = 0;
    uint8_t satsUsed = 0;
    uint8_t satsInView = 0;
    double lat = 0.0;
    double lon = 0.0;
    float altM = 0.0f;
    float hdop = 99.9f;
    float speedKmh = 0.0f;
    char utcTime[12] = "";   // HH:MM:SS
    char utcDate[12] = "";   // DD/MM/YY
    char talker[8] = "";     // GP / GN / BD / GL
    char lastNmea[96] = "";
    char infoTxt[64] = "";
    uint32_t lastSentenceMs = 0;
};

class GnssMonitor {
public:
    GnssMonitor();
    bool begin();
    void loop();
    void pause();
    void resume();
    void setSleep(bool sleep);
    bool isSleeping() const { return _sleeping; }

    const GnssState& state() const { return _state; }
    void printReport(Stream& out) const;

private:
    void parseLine(const char* line);
    bool verifyChecksum(const char* line) const;
    double parseDegMin(const char* field, char hemi) const;
    const char* nextField(const char* p, char* out, size_t outSz) const;

    SoftwareSerial _serial;
    GnssState _state;
    char _lineBuf[120];
    uint8_t _linePos = 0;
    bool _paused = false;
    bool _sleeping = false;
};
