#include "gnss.h"
#include <stdlib.h>
#include <string.h>

// Wio Terminal LoRa-E5 + GNSS Chassis pins: RX = D3 (BCM24), TX = D2 (BCM23)
static constexpr uint8_t GNSS_RX_PIN = 3;
static constexpr uint8_t GNSS_TX_PIN = 2;

GnssMonitor::GnssMonitor() : _serial(GNSS_RX_PIN, GNSS_TX_PIN) {}

static int hexDigit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

bool GnssMonitor::verifyChecksum(const char* line) const {
    if (!line || line[0] != '$') return false;
    uint8_t calc = 0;
    const char* p = line + 1;
    while (*p && *p != '*') {
        calc ^= static_cast<uint8_t>(*p++);
    }
    if (*p != '*') return false;
    int hi = hexDigit(p[1]);
    int lo = hexDigit(p[2]);
    if (hi < 0 || lo < 0) return false;
    return calc == static_cast<uint8_t>((hi << 4) | lo);
}

const char* GnssMonitor::nextField(const char* p, char* out, size_t outSz) const {
    size_t i = 0;
    while (*p && *p != ',' && *p != '*') {
        if (i + 1 < outSz) out[i++] = *p;
        p++;
    }
    out[i] = '\0';
    if (*p == ',') p++;
    return p;
}

double GnssMonitor::parseDegMin(const char* field, char hemi) const {
    if (!field || !field[0]) return 0.0;
    double raw = atof(field);
    int deg = static_cast<int>(raw / 100.0);
    double mins = raw - (deg * 100.0);
    double val = deg + (mins / 60.0);
    if (hemi == 'S' || hemi == 'W') val = -val;
    return val;
}

bool GnssMonitor::begin() {
    _state = GnssState{};
    _linePos = 0;

    // Probe 9600 (standard Quectel L76K/L76-LB/L86) then 38400
    const uint32_t bauds[] = {9600, 38400};
    for (uint32_t b : bauds) {
        _serial.end();
        delay(20);
        _serial.begin(b);
        _serial.listen();

        uint32_t start = millis();
        uint32_t bytesAtBaud = 0;
        _linePos = 0;
        while (millis() - start < 1600) {
            while (_serial.available()) {
                char c = static_cast<char>(_serial.read());
                bytesAtBaud++;
                _state.bytesRx++;
                if (c == '\r') continue;
                if (c == '\n') {
                    if (_linePos > 0) {
                        _lineBuf[_linePos] = '\0';
                        parseLine(_lineBuf);
                        _linePos = 0;
                    }
                } else if (_linePos < sizeof(_lineBuf) - 1) {
                    if (c == '$') _linePos = 0;
                    _lineBuf[_linePos++] = c;
                }
            }
            if (_state.nmeaCount >= 2) {
                _state.detected = true;
                _state.baud = b;
                return true;
            }
            delay(2);
        }
        if (_state.nmeaCount > 0) {
            _state.detected = true;
            _state.baud = b;
            return true;
        }
        // If we got bytes but couldn't parse valid NMEA, keep trying next baud
        (void)bytesAtBaud;
    }

    // Leave listening on 9600 in case GNSS boots slowly
    _serial.end();
    _serial.begin(9600);
    _serial.listen();
    _state.baud = 9600;
    return false;
}

void GnssMonitor::pause() {
    if (!_paused) {
        _serial.stopListening();
        _paused = true;
    }
}

void GnssMonitor::resume() {
    if (_paused && !_sleeping) {
        _serial.listen();
        _paused = false;
    } else if (_paused) {
        _paused = false;
    }
}

void GnssMonitor::setSleep(bool sleep) {
    if (_sleeping == sleep) return;
    if (sleep) {
        // Put Quectel L76-LB/L86 into standby mode ($PMTK161,0*28) and stop SoftSerial RX IRQ
        _serial.print("$PMTK161,0*28\r\n");
        delay(20);
        _serial.stopListening();
        _sleeping = true;
    } else {
        _sleeping = false;
        _serial.listen();
        _serial.print("\r\n$PMTK000*32\r\n");
        delay(20);
    }
}

void GnssMonitor::loop() {
    if (_paused || _sleeping) return;
    while (_serial.available()) {
        char c = static_cast<char>(_serial.read());
        _state.bytesRx++;
        if (c == '\r') continue;
        if (c == '\n') {
            if (_linePos > 0) {
                _lineBuf[_linePos] = '\0';
                parseLine(_lineBuf);
                _linePos = 0;
            }
        } else if (_linePos < sizeof(_lineBuf) - 1) {
            if (c == '$') _linePos = 0;
            _lineBuf[_linePos++] = c;
        }
    }
}

void GnssMonitor::parseLine(const char* line) {
    if (!verifyChecksum(line)) return;

    _state.detected = true;
    _state.nmeaCount++;
    _state.lastSentenceMs = millis();
    strncpy(_state.lastNmea, line, sizeof(_state.lastNmea) - 1);
    _state.lastNmea[sizeof(_state.lastNmea) - 1] = '\0';

    if (strlen(line) < 6) return;
    _state.talker[0] = line[1];
    _state.talker[1] = line[2];
    _state.talker[2] = '\0';

    const char* type = line + 3; // GGA, RMC, GSV, TXT...
    const char* p = strchr(line, ',');
    if (!p) return;
    p++;

    char f[24];

    if (strncmp(type, "GGA", 3) == 0) {
        // $GNGGA,hhmmss.ss,lat,N,lon,E,qual,sats,hdop,alt,M,...
        p = nextField(p, f, sizeof(f)); // time
        if (strlen(f) >= 6) {
            snprintf(_state.utcTime, sizeof(_state.utcTime), "%c%c:%c%c:%c%c",
                     f[0], f[1], f[2], f[3], f[4], f[5]);
        }
        char latStr[20], ns[4], lonStr[20], ew[4];
        p = nextField(p, latStr, sizeof(latStr));
        p = nextField(p, ns, sizeof(ns));
        p = nextField(p, lonStr, sizeof(lonStr));
        p = nextField(p, ew, sizeof(ew));

        p = nextField(p, f, sizeof(f)); // fix quality
        _state.fixQuality = static_cast<uint8_t>(atoi(f));
        _state.hasFix = (_state.fixQuality > 0);

        p = nextField(p, f, sizeof(f)); // sats used
        _state.satsUsed = static_cast<uint8_t>(atoi(f));

        p = nextField(p, f, sizeof(f)); // hdop
        if (f[0]) _state.hdop = static_cast<float>(atof(f));

        p = nextField(p, f, sizeof(f)); // alt
        if (f[0]) _state.altM = static_cast<float>(atof(f));

        if (_state.hasFix && latStr[0] && lonStr[0]) {
            _state.lat = parseDegMin(latStr, ns[0]);
            _state.lon = parseDegMin(lonStr, ew[0]);
        }
    } else if (strncmp(type, "RMC", 3) == 0) {
        // $GNRMC,hhmmss.ss,status,lat,N,lon,E,spd,cog,ddmmyy,...
        p = nextField(p, f, sizeof(f)); // time
        if (strlen(f) >= 6) {
            snprintf(_state.utcTime, sizeof(_state.utcTime), "%c%c:%c%c:%c%c",
                     f[0], f[1], f[2], f[3], f[4], f[5]);
        }
        char status[4], latStr[20], ns[4], lonStr[20], ew[4];
        p = nextField(p, status, sizeof(status));
        p = nextField(p, latStr, sizeof(latStr));
        p = nextField(p, ns, sizeof(ns));
        p = nextField(p, lonStr, sizeof(lonStr));
        p = nextField(p, ew, sizeof(ew));
        p = nextField(p, f, sizeof(f)); // speed knots
        if (f[0]) _state.speedKmh = static_cast<float>(atof(f) * 1.852);
        p = nextField(p, f, sizeof(f)); // course
        p = nextField(p, f, sizeof(f)); // date ddmmyy
        if (strlen(f) >= 6) {
            snprintf(_state.utcDate, sizeof(_state.utcDate), "%c%c/%c%c/%c%c",
                     f[0], f[1], f[2], f[3], f[4], f[5]);
        }
        if (status[0] == 'A' && latStr[0] && lonStr[0]) {
            _state.hasFix = true;
            _state.lat = parseDegMin(latStr, ns[0]);
            _state.lon = parseDegMin(lonStr, ew[0]);
        }
    } else if (strncmp(type, "GSV", 3) == 0) {
        // $GPGSV,totalMsgs,msgNum,satsInView,...
        p = nextField(p, f, sizeof(f));
        p = nextField(p, f, sizeof(f));
        p = nextField(p, f, sizeof(f));
        uint8_t view = static_cast<uint8_t>(atoi(f));
        if (view > _state.satsInView || view == 0) {
            _state.satsInView = view;
        }
    } else if (strncmp(type, "TXT", 3) == 0) {
        // $GPTXT,01,01,02,ANTENNA OPEN*25
        p = nextField(p, f, sizeof(f));
        p = nextField(p, f, sizeof(f));
        p = nextField(p, f, sizeof(f));
        p = nextField(p, f, sizeof(f));
        if (f[0]) {
            strncpy(_state.infoTxt, f, sizeof(_state.infoTxt) - 1);
            _state.infoTxt[sizeof(_state.infoTxt) - 1] = '\0';
        }
    }
}

void GnssMonitor::printReport(Stream& out) const {
    out.println("=== GNSS / GPS MODULE (D3/D2 SoftSerial) ===");
    if (!_state.detected) {
        out.printf("Status:    NOT DETECTED (rxBytes=%lu on D3/BCM24)\r\n",
                   static_cast<unsigned long>(_state.bytesRx));
        return;
    }
    out.printf("Status:    %s @ %lu baud (NMEA=%lu, bytes=%lu, talker=%s)\r\n",
               _sleeping ? "SLEEPING" : "OK",
               static_cast<unsigned long>(_state.baud),
               static_cast<unsigned long>(_state.nmeaCount),
               static_cast<unsigned long>(_state.bytesRx),
               _state.talker);
    out.printf("Fix:       %s (qual=%u, satsUsed=%u, satsInView=%u, HDOP=%.1f)\r\n",
               _state.hasFix ? "LOCKED" : "NO FIX (searching)",
               _state.fixQuality, _state.satsUsed, _state.satsInView, _state.hdop);
    if (_state.hasFix) {
        out.printf("Position:  %.6f, %.6f  Alt: %.1fm  Spd: %.1f km/h\r\n",
                   _state.lat, _state.lon, _state.altM, _state.speedKmh);
    }
    if (_state.utcTime[0]) {
        out.printf("UTC:       %s %s\r\n",
                   _state.utcDate[0] ? _state.utcDate : "",
                   _state.utcTime);
    }
    if (_state.infoTxt[0]) {
        out.printf("Info:      %s\r\n", _state.infoTxt);
    }
    out.printf("Last NMEA: %s\r\n", _state.lastNmea);
}
