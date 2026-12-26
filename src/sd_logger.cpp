#include "sd_logger.h"
#include <Seeed_FS.h>
#include "SD/Seeed_SD.h"

static constexpr const char* kCsvHeader =
    "uptime_ms,utc_date,utc_time,gps_fix,lat,lon,alt_m,sats,hdop,"
    "preset,freq_mhz,sf,bw,sync,proto,pkt_type,node_id,rssi_dbm,snr_db,len_bytes,"
    "bat_pct,bat_mv,hex_payload";

const char* SdLogger::cardTypeStr() const {
    switch (_state.cardType) {
        case CARD_MMC:  return "MMC";
        case CARD_SD:   return "SD";
        case CARD_SDHC: return "SDHC";
        default:        return "NONE";
    }
}

bool SdLogger::begin() {
    _state = SdState{};

    pinMode(SDCARD_DET_PIN, INPUT_PULLUP);
    delay(5);
    _state.cardInsertedPin = (digitalRead(SDCARD_DET_PIN) == LOW);

    if (!SD.begin(SDCARD_SS_PIN, SDCARD_SPI)) {
        _state.mounted = false;
        snprintf(_state.lastError, sizeof(_state.lastError),
                 _state.cardInsertedPin ? "SD.begin failed (format FAT32?)" : "No microSD card inserted");
        return false;
    }

    _state.cardType = static_cast<uint8_t>(SD.cardType());
    if (_state.cardType == CARD_NONE) {
        _state.mounted = false;
        snprintf(_state.lastError, sizeof(_state.lastError), "No microSD card detected");
        return false;
    }

    _state.cardSizeMb = static_cast<uint32_t>(SD.cardSize() / (1024ULL * 1024ULL));
    _state.mounted = true;

    if (!openOrCreateSessionFile()) {
        _state.mounted = false;
        return false;
    }
    _state.lastError[0] = '\0';
    return true;
}

bool SdLogger::remount() {
    SD.end();
    delay(30);
    return begin();
}

bool SdLogger::openOrCreateSessionFile() {
    char candidate[24];
    for (uint16_t i = 1; i <= 999; ++i) {
        snprintf(candidate, sizeof(candidate), "/lora_%03u.csv", i);
        if (!SD.exists(candidate)) {
            strncpy(_state.logPath, candidate, sizeof(_state.logPath) - 1);
            _state.logPath[sizeof(_state.logPath) - 1] = '\0';
            File f = SD.open(_state.logPath, FILE_WRITE);
            if (!f) {
                snprintf(_state.lastError, sizeof(_state.lastError), "Failed to create %s", _state.logPath);
                return false;
            }
            f.println(kCsvHeader);
            f.flush();
            f.close();
            return true;
        }
    }
    snprintf(_state.lastError, sizeof(_state.lastError), "Log file limit (999) reached");
    return false;
}

bool SdLogger::appendRow(const char* row) {
    if (!_state.mounted || !_state.logPath[0]) return false;
    File f = SD.open(_state.logPath, FILE_APPEND);
    if (!f) {
        _state.writeErrors++;
        snprintf(_state.lastError, sizeof(_state.lastError), "Open append failed");
        return false;
    }
    size_t written = f.println(row);
    f.flush();
    f.close();
    if (written == 0) {
        _state.writeErrors++;
        snprintf(_state.lastError, sizeof(_state.lastError), "Write failed");
        return false;
    }
    return true;
}

bool SdLogger::logPacket(const LoRaPacket& pkt, const LoRaPreset& preset,
                         const GnssState& gnss, const BatteryState& bat) {
    if (!_state.mounted) return false;

    const bool isRfPkt = (strcmp(pkt.proto, "RF") == 0);
    const char* freqCol = (isRfPkt && strncmp(pkt.nodeId, "RF:", 3) == 0) ? (pkt.nodeId + 3) : preset.freqMhz;
    const char* syncCol = isRfPkt ? "RF" : (preset.netPublic ? "0x34" : "0x12");

    char row[352];
    snprintf(row, sizeof(row),
             "%lu,%s,%s,%u,%.6f,%.6f,%.1f,%u,%.1f,%s,%s,%s,%s,%s,%s,%s,%s,%d,%d,%u,%u,%u,%s",
             static_cast<unsigned long>(pkt.timestampMs),
             gnss.utcDate[0] ? gnss.utcDate : "",
             gnss.utcTime[0] ? gnss.utcTime : "",
             gnss.hasFix ? 1 : 0,
             gnss.hasFix ? gnss.lat : 0.0,
             gnss.hasFix ? gnss.lon : 0.0,
             gnss.hasFix ? gnss.altM : 0.0f,
             gnss.satsUsed,
             gnss.hdop,
             preset.shortName,
             freqCol,
             preset.sf,
             preset.bw,
             syncCol,
             pkt.proto,
             pkt.pktType,
             pkt.nodeId,
             pkt.rssi,
             pkt.snr,
             pkt.len,
             bat.detected ? bat.soc : 0,
             bat.detected ? bat.voltageMv : 0,
             pkt.rawHex);

    if (appendRow(row)) {
        _state.packetsLogged++;
        return true;
    }
    return false;
}

bool SdLogger::logEvent(const char* proto, const char* eventType, const char* nodeId,
                        const char* freqMhz, const char* sf, const char* bw, bool netPublic,
                        int16_t rssi, const GnssState& gnss, const BatteryState& bat,
                        const char* noteHex) {
    if (!_state.mounted) return false;

    char row[352];
    snprintf(row, sizeof(row),
             "%lu,%s,%s,%u,%.6f,%.6f,%.1f,%u,%.1f,%s,%s,%s,%s,%s,%s,%s,%s,%d,0,0,%u,%u,%s",
             static_cast<unsigned long>(millis()),
             gnss.utcDate[0] ? gnss.utcDate : "",
             gnss.utcTime[0] ? gnss.utcTime : "",
             gnss.hasFix ? 1 : 0,
             gnss.hasFix ? gnss.lat : 0.0,
             gnss.hasFix ? gnss.lon : 0.0,
             gnss.hasFix ? gnss.altM : 0.0f,
             gnss.satsUsed,
             gnss.hdop,
             eventType,
             freqMhz,
             sf,
             bw,
             netPublic ? "0x34" : "0x12",
             proto,
             eventType,
             nodeId,
             rssi,
             bat.detected ? bat.soc : 0,
             bat.detected ? bat.voltageMv : 0,
             noteHex ? noteHex : "");

    if (appendRow(row)) {
        _state.eventsLogged++;
        return true;
    }
    return false;
}

void SdLogger::printReport(Stream& out) const {
    out.println("=== MICROSD LOGGER (SPI2) ===");
    out.printf("DetectPin: %s\r\n", _state.cardInsertedPin ? "CARD PRESENT" : "EMPTY");
    if (!_state.mounted) {
        out.printf("Status:    NOT MOUNTED (%s)\r\n", _state.lastError);
        return;
    }
    out.printf("Status:    MOUNTED (%s, %lu MB)\r\n",
               cardTypeStr(), static_cast<unsigned long>(_state.cardSizeMb));
    out.printf("Log File:  %s\r\n", _state.logPath);
    out.printf("Logged:    %lu packets, %lu events (errors=%lu)\r\n",
               static_cast<unsigned long>(_state.packetsLogged),
               static_cast<unsigned long>(_state.eventsLogged),
               static_cast<unsigned long>(_state.writeErrors));
}

void SdLogger::listLogs(Stream& out) const {
    if (!_state.mounted) {
        out.println("microSD not mounted.");
        return;
    }
    File root = SD.open("/");
    if (!root) {
        out.println("Failed to open /");
        return;
    }
    out.println("Files on microSD (/):");
    int shown = 0;
    while (true) {
        File entry = root.openNextFile();
        if (!entry) break;
        if (!entry.isDirectory()) {
            out.printf("  %-20s %lu bytes\r\n", entry.name(), static_cast<unsigned long>(entry.size()));
            shown++;
        }
        entry.close();
        if (shown >= 30) {
            out.println("  ... (truncated)");
            break;
        }
    }
    root.close();
    if (shown == 0) out.println("  (empty)");
}

void SdLogger::dumpCurrentLog(Stream& out) const {
    if (!_state.mounted || !_state.logPath[0]) {
        out.println("No active log file.");
        return;
    }
    File f = SD.open(_state.logPath, FILE_READ);
    if (!f) {
        out.printf("Failed to open %s\r\n", _state.logPath);
        return;
    }
    out.printf("--- BEGIN %s (%lu bytes) ---\r\n", _state.logPath, static_cast<unsigned long>(f.size()));
    while (f.available()) {
        out.write(static_cast<uint8_t>(f.read()));
    }
    out.printf("--- END %s ---\r\n", _state.logPath);
    f.close();
}
