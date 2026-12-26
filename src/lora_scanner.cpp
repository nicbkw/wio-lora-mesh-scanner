#include "lora_scanner.h"
#include <ctype.h>

static const LoRaPreset kPresets[] = {
    // LoRaWAN EU868 mandatory channels (sync word 0x34, NET=ON)
    {"LW 868.1 SF7",  "LoRaWAN EU868 Ch0 SF7",  "868.1",   "SF7",  "125",  8,  8, true,  5000, PresetKind::LORAWAN},
    {"LW 868.3 SF7",  "LoRaWAN EU868 Ch1 SF7",  "868.3",   "SF7",  "125",  8,  8, true,  5000, PresetKind::LORAWAN},
    {"LW 868.5 SF7",  "LoRaWAN EU868 Ch2 SF7",  "868.5",   "SF7",  "125",  8,  8, true,  5000, PresetKind::LORAWAN},
    {"LW 868.1 SF9",  "LoRaWAN EU868 Ch0 SF9",  "868.1",   "SF9",  "125",  8,  8, true,  6000, PresetKind::LORAWAN},
    {"LW 868.3 SF12", "LoRaWAN EU868 Ch1 SF12", "868.3",   "SF12", "125",  8,  8, true,  8000, PresetKind::LORAWAN},
    // MeshCore UK/EU Narrow (sync word 0x12, NET=OFF) — auto-enabled if LoRa-E5 supports BW 62.5
    {"MC UK 869.618", "MeshCore UK/EU Narrow",  "869.618", "SF8",  "62.5", 16, 16, false, 7000, PresetKind::MESHCORE},
    // EU868 Mesh SRD band 869.525 MHz (sync word 0x12, NET=OFF — MeshCore EU/UK Wide, private LoRa Mesh)
    {"MESH 869.5 SF11","Mesh 869.525 SF11/250", "869.525", "SF11", "250",  16, 16, false, 8000, PresetKind::MESH_BAND},
    {"MESH 869.5 SF10","Mesh 869.525 SF10/250", "869.525", "SF10", "250",  16, 16, false, 6000, PresetKind::MESH_BAND},
    {"MESH 869.5 SF7", "Mesh 869.525 SF7/250",  "869.525", "SF7",  "250",  16, 16, false, 5000, PresetKind::MESH_BAND},
    // Generic EU868 P2P
    {"P2P 868.0 SF7", "LoRa P2P 868.0 SF7/125", "868.0",   "SF7",  "125",  8,  8, false, 5000, PresetKind::P2P},
    // Fast RF Energy / Burst Watchers (catches Meshtastic 0x2B & MeshCore Narrow BW62.5 via rapid AT+TEST=RSSI)
    {"RF 869.525",    "RF Burst 869.525 MeshEU","869.525", "RSSI", "250", 16, 16, false, 6000, PresetKind::RF_WATCH},
    {"RF 869.618",    "RF Burst 869.618 MC-UK", "869.618", "RSSI", "125", 16, 16, false, 6000, PresetKind::RF_WATCH},
    {"RF MESH DUAL",  "RF Dual .525 + .618",    "DUAL",    "RSSI", "125", 16, 16, false, 8000, PresetKind::RF_WATCH},
};

static constexpr uint8_t kPresetCount = sizeof(kPresets) / sizeof(kPresets[0]);

static int hexVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static size_t hexToBytes(const String& hex, uint8_t* out, size_t maxOut) {
    size_t n = 0;
    int hi = -1;
    for (size_t i = 0; i < hex.length() && n < maxOut; ++i) {
        int v = hexVal(hex[i]);
        if (v < 0) continue;
        if (hi < 0) {
            hi = v;
        } else {
            out[n++] = static_cast<uint8_t>((hi << 4) | v);
            hi = -1;
        }
    }
    return n;
}

static String extractAfter(const String& text, const char* key) {
    int idx = text.indexOf(key);
    if (idx < 0) return "";
    idx += strlen(key);
    int end = text.indexOf('\n', idx);
    String sub = (end >= 0) ? text.substring(idx, end) : text.substring(idx);
    sub.trim();
    return sub;
}

void LoRaScanner::drainInput() {
    while (Serial1.available()) {
        Serial1.read();
    }
}

bool LoRaScanner::sendAT(const char* cmd, String& resp, uint32_t timeoutMs, const char* expect) {
    if (_beforeAt) _beforeAt();
    drainInput();
    resp = "";
    Serial1.print(cmd);
    Serial1.print("\r\n");
    Serial1.flush();

    uint32_t start = millis();
    uint32_t lastByteMs = start;
    while (millis() - start < timeoutMs) {
        while (Serial1.available()) {
            char c = static_cast<char>(Serial1.read());
            resp += c;
            lastByteMs = millis();
        }
        if (expect && resp.indexOf(expect) >= 0) {
            delay(25);
            while (Serial1.available()) {
                resp += static_cast<char>(Serial1.read());
            }
            if (_afterAt) _afterAt();
            return true;
        }
        if (resp.length() > 0 && (millis() - lastByteMs) > 120 && !expect) {
            break;
        }
        delay(2);
    }
    if (_afterAt) _afterAt();
    if (expect) {
        return resp.indexOf(expect) >= 0;
    }
    return resp.length() > 0;
}

bool LoRaScanner::begin(Stream* logOut) {
    _log = logOut;
    _info = LoRaInfo{};
    initRfChannels();

    const uint32_t bauds[] = {9600, 115200};
    String resp;
    for (uint32_t b : bauds) {
        Serial1.end();
        delay(20);
        Serial1.begin(b);
        delay(100);
        // Send wake-up/sync AT attempts
        for (int attempt = 0; attempt < 3; ++attempt) {
            if (sendAT("AT", resp, 500, "+AT: OK")) {
                _info.detected = true;
                _info.baud = b;
                break;
            }
            delay(80);
        }
        if (_info.detected) break;
    }

    if (!_info.detected) {
        snprintf(_info.lastError, sizeof(_info.lastError), "No AT reply on Serial1 (9600/115200)");
        _stateChanged = true;
        return false;
    }

    // Query firmware version
    if (sendAT("AT+VER", resp, 600, "+VER:")) {
        String v = extractAfter(resp, "+VER:");
        v.toCharArray(_info.version, sizeof(_info.version));
    }

    // Query IDs (DevAddr, DevEui, AppEui) — wait for 3rd line ("AppEui") so all 3 lines arrive at 9600 baud
    if (sendAT("AT+ID", resp, 1000, "AppEui")) {
        String da = extractAfter(resp, "DevAddr,");
        String de = extractAfter(resp, "DevEui,");
        String ae = extractAfter(resp, "AppEui,");
        da.toCharArray(_info.devAddr, sizeof(_info.devAddr));
        de.toCharArray(_info.devEui, sizeof(_info.devEui));
        ae.toCharArray(_info.appEui, sizeof(_info.appEui));
    }

    // Optional module temp & VDD
    if (sendAT("AT+TEMP", resp, 500, "+TEMP:")) {
        String t = extractAfter(resp, "+TEMP:");
        t.toCharArray(_info.tempStr, sizeof(_info.tempStr));
    }
    if (sendAT("AT+VDD", resp, 500, "+VDD:")) {
        String v = extractAfter(resp, "+VDD:");
        v.toCharArray(_info.vddStr, sizeof(_info.vddStr));
    }

    // Enter TEST (raw LoRa P2P/Sniffer) mode
    if (sendAT("AT+MODE=TEST", resp, 800, "+MODE: TEST")) {
        _info.testModeOk = true;
    } else {
        snprintf(_info.lastError, sizeof(_info.lastError), "AT+MODE=TEST failed");
        _stateChanged = true;
        return false;
    }

    // Probe whether BW 62.5 is accepted by this LoRa-E5 firmware
    if (sendAT("AT+TEST=RFCFG,869.618,SF8,62.5,16,16,14,ON,OFF,OFF", resp, 800, "+TEST: RFCFG")) {
        _info.bw62Supported = (resp.indexOf("ERROR") < 0);
    } else {
        _info.bw62Supported = false;
    }

    for (uint8_t i = 0; i < kPresetCount; ++i) {
        if (strcmp(kPresets[i].bw, "62.5") == 0) {
            _presetSupported[i] = _info.bw62Supported;
        } else {
            _presetSupported[i] = true;
        }
    }

    // Baseline RF energy check on UK/EU Mesh channels (869.618 & 869.525 MHz)
    int16_t euRssi = -120;
    if (measureRssiFast("869.525", euRssi)) {
        _info.meshEuRssi = euRssi;
        _info.meshEuPeakRssi = euRssi;
        _rfCh[0].lastRssi = euRssi;
        _rfCh[0].peakRssi = euRssi;
        if (euRssi <= -95) {
            _rfCh[0].floorRssi = euRssi;
            _rfCh[0].floorQ4 = euRssi * 16;
            _rfCh[0].floorInit = true;
        }
    }
    int16_t ukRssi = -120;
    if (measureRssiFast("869.618", ukRssi)) {
        _info.meshUkRssi = ukRssi;
        _info.meshUkPeakRssi = ukRssi;
        _rfCh[1].lastRssi = ukRssi;
        _rfCh[1].peakRssi = ukRssi;
        if (ukRssi <= -95) {
            _rfCh[1].floorRssi = ukRssi;
            _rfCh[1].floorQ4 = ukRssi * 16;
            _rfCh[1].floorInit = true;
        }
    }

    _presetIdx = findNextSupported(0, 1);
    applyCurrentPreset();
    _stateChanged = true;
    return true;
}

void LoRaScanner::initRfChannels() {
    _rfCh[0] = RfChannelWatch{};
    _rfCh[0].freqMhz = "869.525";
    _rfCh[0].shortTag = "RF:869.525";
    _rfCh[0].hint = "MeshEU";
    for (uint8_t i = 0; i < RfChannelWatch::HIST_LEN; ++i) _rfCh[0].history[i] = -120;

    _rfCh[1] = RfChannelWatch{};
    _rfCh[1].freqMhz = "869.618";
    _rfCh[1].shortTag = "RF:869.618";
    _rfCh[1].hint = "MC-UK";
    for (uint8_t i = 0; i < RfChannelWatch::HIST_LEN; ++i) _rfCh[1].history[i] = -120;
}

bool LoRaScanner::measureRssiFast(const char* freqMhz, int16_t& outRssi) {
    char cmd[48];
    snprintf(cmd, sizeof(cmd), "AT+TEST=RSSI,%s,1", freqMhz);

    if (_beforeAt) _beforeAt();
    drainInput();
    Serial1.print(cmd);
    Serial1.print("\r\n");
    Serial1.flush();

    char lineBuf[80];
    size_t pos = 0;
    bool ok = false;
    uint32_t start = millis();

    while (millis() - start < 260) {
        while (Serial1.available()) {
            char c = static_cast<char>(Serial1.read());
            if (c == '\r') continue;
            if (c == '\n') {
                lineBuf[pos] = '\0';
                const char* p = strstr(lineBuf, "RSSI,");
                if (!p) p = strstr(lineBuf, "RSSI:");
                if (p) {
                    p += 5;
                    while (*p == ' ') p++;
                    char* endPtr = nullptr;
                    long val = strtol(p, &endPtr, 10);
                    if (endPtr != p && val >= -140 && val <= 15) {
                        outRssi = static_cast<int16_t>(val);
                        ok = true;
                        break;
                    }
                }
                pos = 0;
            } else if (pos + 1 < sizeof(lineBuf)) {
                lineBuf[pos++] = c;
            }
        }
        if (ok) break;
        delay(1);
    }

    if (_afterAt) _afterAt();
    return ok;
}

int16_t LoRaScanner::measureRssi(const char* freqMhz) {
    int16_t val = -120;
    if (measureRssiFast(freqMhz, val)) return val;
    return -120;
}

bool LoRaScanner::isRfWatchPreset() const {
    return kPresets[_presetIdx].kind == PresetKind::RF_WATCH;
}

bool LoRaScanner::isRfDualPreset() const {
    return isRfWatchPreset() && strcmp(kPresets[_presetIdx].freqMhz, "DUAL") == 0;
}

uint8_t LoRaScanner::activeRfWatchChannel() const {
    if (strcmp(kPresets[_presetIdx].freqMhz, "869.618") == 0) return 1;
    return 0;
}

int16_t LoRaScanner::rfThreshold(uint8_t chIdx) const {
    const RfChannelWatch& ch = _rfCh[chIdx & 1];
    int16_t th = ch.floorRssi + static_cast<int16_t>(_rfMarginDb);
    if (th < -105) th = -105;
    if (th > -90) th = -90;
    return th;
}

void LoRaScanner::setRfMarginDb(uint8_t db) {
    if (db < 4) db = 4;
    if (db > 30) db = 30;
    _rfMarginDb = db;
    _stateChanged = true;
}

void LoRaScanner::resetRfStats() {
    for (uint8_t i = 0; i < 2; ++i) {
        _rfCh[i].peakRssi = _rfCh[i].lastRssi;
        _rfCh[i].floorInit = false;
        _rfCh[i].inBurst = false;
        _rfCh[i].burstCount = 0;
        _rfCh[i].sampleCount = 0;
        _rfCh[i].histHead = 0;
        _rfCh[i].histCount = 0;
        for (uint8_t j = 0; j < RfChannelWatch::HIST_LEN; ++j) _rfCh[i].history[j] = -120;
    }
    _info.meshEuPeakRssi = _info.meshEuRssi;
    _info.meshUkPeakRssi = _info.meshUkRssi;
    _stateChanged = true;
}

bool LoRaScanner::selectRfWatch(const char* target) {
    const char* wantFreq = "DUAL";
    if (target && target[0]) {
        if (strcasecmp(target, "eu") == 0 || strcmp(target, "869.525") == 0) {
            wantFreq = "869.525";
        } else if (strcasecmp(target, "uk") == 0 || strcmp(target, "869.618") == 0) {
            wantFreq = "869.618";
        }
    }
    for (uint8_t i = 0; i < kPresetCount; ++i) {
        if (kPresets[i].kind == PresetKind::RF_WATCH && strcmp(kPresets[i].freqMhz, wantFreq) == 0) {
            setAutoScan(false);
            selectPreset(i);
            return true;
        }
    }
    return false;
}

uint8_t LoRaScanner::presetCount() const {
    return kPresetCount;
}

const LoRaPreset& LoRaScanner::preset(uint8_t idx) const {
    return kPresets[idx % kPresetCount];
}

const LoRaPreset& LoRaScanner::currentPreset() const {
    return kPresets[_presetIdx];
}

bool LoRaScanner::isPresetSupported(uint8_t idx) const {
    return idx < kPresetCount && _presetSupported[idx];
}

uint32_t LoRaScanner::presetHits(uint8_t idx) const {
    return idx < kPresetCount ? _presetHits[idx] : 0;
}

uint8_t LoRaScanner::findNextSupported(uint8_t startIdx, int8_t dir) const {
    for (uint8_t step = 0; step < kPresetCount; ++step) {
        int idx = (static_cast<int>(startIdx) + dir * static_cast<int>(step)) % kPresetCount;
        if (idx < 0) idx += kPresetCount;
        if (_presetSupported[idx]) return static_cast<uint8_t>(idx);
    }
    return 0;
}

bool LoRaScanner::applyCurrentPreset() {
    if (!_info.detected || !_info.testModeOk) return false;

    flushOpenBursts();

    const LoRaPreset& p = kPresets[_presetIdx];
    String resp;
    _info.rxActive = false;
    _hasPendingMeta = false;
    _rxLine = "";

    if (p.kind == PresetKind::RF_WATCH) {
        // Configure front-end filter BW (250 kHz for Mesh EU 869.525, 125 kHz for UK Narrow / Dual selectivity)
        const char* cfgFreq = (strcmp(p.freqMhz, "869.618") == 0) ? "869.618" : "869.525";
        char cmd[96];
        snprintf(cmd, sizeof(cmd), "AT+TEST=RFCFG,%s,SF11,%s,16,16,14,ON,OFF,OFF", cfgFreq, p.bw);
        if (!sendAT(cmd, resp, 800, "+TEST: RFCFG")) {
            snprintf(_info.lastError, sizeof(_info.lastError), "RFCFG err on %s", p.shortName);
            _info.rfCfgOk = false;
            _stateChanged = true;
            return false;
        }
        _info.rfCfgOk = true;
        _info.rxActive = true;
        _info.lastError[0] = '\0';
        _presetStartMs = millis();
        _dwellExtraMs = 0;
        _rfLastPollMs = 0;
        _rfDualToggle = 0;
        pollRfWatch();
        _stateChanged = true;
        return true;
    }

    char cmd[96];
    snprintf(cmd, sizeof(cmd),
             "AT+TEST=RFCFG,%s,%s,%s,%u,%u,14,ON,OFF,%s",
             p.freqMhz, p.sf, p.bw, p.txPr, p.rxPr,
             p.netPublic ? "ON" : "OFF");

    if (!sendAT(cmd, resp, 800, "+TEST: RFCFG")) {
        snprintf(_info.lastError, sizeof(_info.lastError), "RFCFG err on %s", p.shortName);
        _info.rfCfgOk = false;
        _stateChanged = true;
        return false;
    }

    // Sample live RF energy on this channel (and MeshCore UK 869.618 when on 869.525)
    int16_t rssi = measureRssi(p.freqMhz);
    _info.lastChannelRssi = rssi;
    if (strcmp(p.freqMhz, "869.525") == 0) {
        _info.meshEuRssi = rssi;
        if (rssi > _info.meshEuPeakRssi) _info.meshEuPeakRssi = rssi;
        int16_t uk = measureRssi("869.618");
        _info.meshUkRssi = uk;
        if (uk > _info.meshUkPeakRssi) _info.meshUkPeakRssi = uk;
    }

    _info.rfCfgOk = true;
    // Re-apply RFCFG if measureRssi tuned away to 869.618
    if (strcmp(p.freqMhz, "869.525") == 0) {
        sendAT(cmd, resp, 800, "+TEST: RFCFG");
    }
    if (!sendAT("AT+TEST=RXLRPKT", resp, 800, "+TEST: RXLRPKT")) {
        snprintf(_info.lastError, sizeof(_info.lastError), "RXLRPKT err");
        _info.rxActive = false;
        _stateChanged = true;
        return false;
    }

    _info.rxActive = true;
    _info.lastError[0] = '\0';
    _presetStartMs = millis();
    _dwellExtraMs = 0;
    _stateChanged = true;
    return true;
}

void LoRaScanner::setAutoScan(bool enable) {
    _autoScan = enable;
    _presetStartMs = millis();
    _dwellExtraMs = 0;
    if (_radioSleeping) {
        _radioSleeping = false;
        String resp;
        sendAT("AT", resp, 300, "+AT: OK");
        applyCurrentPreset();
    }
    _stateChanged = true;
}

void LoRaScanner::setEcoMode(bool enable) {
    _ecoMode = enable;
    if (!enable && _radioSleeping) {
        _radioSleeping = false;
        String resp;
        sendAT("AT", resp, 300, "+AT: OK");
        applyCurrentPreset();
    }
    _stateChanged = true;
}

void LoRaScanner::nextPreset() {
    uint8_t next = findNextSupported((_presetIdx + 1) % kPresetCount, 1);
    _presetIdx = next;
    applyCurrentPreset();
}

void LoRaScanner::prevPreset() {
    uint8_t prev = findNextSupported((_presetIdx + kPresetCount - 1) % kPresetCount, -1);
    _presetIdx = prev;
    applyCurrentPreset();
}

void LoRaScanner::selectPreset(uint8_t idx) {
    if (idx >= kPresetCount) return;
    if (!_presetSupported[idx]) return;
    _presetIdx = idx;
    applyCurrentPreset();
}

void LoRaScanner::clearHistory() {
    _packetHead = 0;
    _packetCount = 0;
    _totalPackets = 0;
    _nodeCount = 0;
    for (uint8_t i = 0; i < MAX_NODES; ++i) _nodes[i].active = false;
    for (uint8_t i = 0; i < kPresetCount; ++i) _presetHits[i] = 0;
    _stateChanged = true;
}

void LoRaScanner::sendRawAT(const char* cmd, Stream& out) {
    if (!_info.detected) {
        out.println("LoRa-E5 not detected.");
        return;
    }
    String resp;
    sendAT(cmd, resp, 1000, nullptr);
    out.print(resp);
    if (!resp.endsWith("\n")) out.println();
    // Re-arm RX if user didn't leave test mode
    if (_info.testModeOk && strstr(cmd, "AT+MODE=") == nullptr) {
        applyCurrentPreset();
    }
}

float LoRaScanner::dwellProgress() const {
    if (!_autoScan || !_info.rxActive) return 0.0f;
    uint32_t target = kPresets[_presetIdx].dwellMs + _dwellExtraMs;
    uint32_t elapsed = millis() - _presetStartMs;
    if (elapsed >= target) return 1.0f;
    return static_cast<float>(elapsed) / static_cast<float>(target);
}

void LoRaScanner::pollRfWatch() {
    uint8_t chIdx = 0;
    if (isRfDualPreset()) {
        chIdx = _rfDualToggle & 1;
        _rfDualToggle ^= 1;
    } else {
        chIdx = activeRfWatchChannel();
    }

    int16_t rssi = -120;
    if (measureRssiFast(_rfCh[chIdx].freqMhz, rssi)) {
        feedRfSample(chIdx, rssi);
    }
    _rfLastPollMs = millis();
}

void LoRaScanner::feedRfSample(uint8_t chIdx, int16_t rssi) {
    RfChannelWatch& ch = _rfCh[chIdx & 1];
    uint32_t now = millis();

    ch.lastRssi = rssi;
    ch.sampleCount++;
    if (rssi > ch.peakRssi) ch.peakRssi = rssi;

    _info.lastChannelRssi = rssi;
    if (chIdx == 0) {
        _info.meshEuRssi = rssi;
        if (rssi > _info.meshEuPeakRssi) _info.meshEuPeakRssi = rssi;
    } else {
        _info.meshUkRssi = rssi;
        if (rssi > _info.meshUkPeakRssi) _info.meshUkPeakRssi = rssi;
    }

    int16_t clamped = rssi;
    if (clamped < -125) clamped = -125;
    if (clamped > 0) clamped = 0;
    ch.history[ch.histHead] = static_cast<int8_t>(clamped);
    ch.histHead = (ch.histHead + 1) % RfChannelWatch::HIST_LEN;
    if (ch.histCount < RfChannelWatch::HIST_LEN) ch.histCount++;

    if (!ch.floorInit) {
        int16_t initFloor = (rssi <= -95) ? rssi : -110;
        ch.floorRssi = initFloor;
        ch.floorQ4 = initFloor * 16;
        ch.floorInit = true;
    }

    int16_t threshold = rfThreshold(chIdx);
    bool isHigh = (rssi >= threshold);

    if (isHigh) {
        if (!ch.inBurst) {
            ch.inBurst = true;
            ch.burstStartMs = now;
            ch.burstLastHighMs = now;
            ch.burstPeakRssi = rssi;
            ch.burstFloorSnap = ch.floorRssi;
            ch.burstHits = 1;
            _stateChanged = true;
        } else {
            ch.burstLastHighMs = now;
            ch.burstHits++;
            if (rssi > ch.burstPeakRssi) ch.burstPeakRssi = rssi;
            // Cap a continuous carrier/burst chunk at 4s so we still report promptly
            if (now - ch.burstStartMs >= 4000) {
                emitRfBurst(chIdx);
                ch.inBurst = false;
            }
        }
    } else {
        if (ch.inBurst && (now - ch.burstLastHighMs >= 220)) {
            emitRfBurst(chIdx);
            ch.inBurst = false;
        }
        // Gently track ambient noise floor on quiet samples
        if (rssi < threshold - 2) {
            ch.floorQ4 += ((rssi * 16) - ch.floorQ4) / 16;
            if (ch.floorQ4 < -122 * 16) ch.floorQ4 = -122 * 16;
            if (ch.floorQ4 > -94 * 16) ch.floorQ4 = -94 * 16;
            ch.floorRssi = ch.floorQ4 / 16;
        }
    }
}

void LoRaScanner::emitRfBurst(uint8_t chIdx) {
    RfChannelWatch& ch = _rfCh[chIdx & 1];
    uint32_t dur = (ch.burstLastHighMs >= ch.burstStartMs)
                       ? (ch.burstLastHighMs - ch.burstStartMs + 65)
                       : 65;
    if (dur > 60000) dur = 60000;
    int16_t delta = ch.burstPeakRssi - ch.burstFloorSnap;
    if (delta < 0) delta = 0;
    if (delta > 127) delta = 127;

    LoRaPacket pkt{};
    pkt.timestampMs = millis();
    pkt.presetIdx = _presetIdx;
    pkt.rssi = ch.burstPeakRssi;
    pkt.snr = static_cast<int8_t>(delta); // dB above ambient noise floor
    pkt.len = static_cast<uint16_t>(dur); // Burst duration in ms for RF proto
    strncpy(pkt.proto, "RF", sizeof(pkt.proto) - 1);
    strncpy(pkt.pktType, "BURST", sizeof(pkt.pktType) - 1);
    strncpy(pkt.nodeId, ch.shortTag, sizeof(pkt.nodeId) - 1);
    snprintf(pkt.preview, sizeof(pkt.preview), "+%ddB %lums",
             static_cast<int>(delta), static_cast<unsigned long>(dur));
    snprintf(pkt.rawHex, sizeof(pkt.rawHex), "dur=%lums flr=%d hits=%u",
             static_cast<unsigned long>(dur), static_cast<int>(ch.burstFloorSnap),
             static_cast<unsigned>(ch.burstHits));

    char extra[20];
    snprintf(extra, sizeof(extra), "+%ddB %lums",
             static_cast<int>(delta), static_cast<unsigned long>(dur));

    _packets[_packetHead] = pkt;
    _packetHead = (_packetHead + 1) % MAX_PACKETS;
    if (_packetCount < MAX_PACKETS) _packetCount++;
    _totalPackets++;
    _presetHits[_presetIdx]++;
    ch.burstCount++;

    upsertNode(pkt, extra);

    if (_autoScan && _dwellExtraMs < 10000) {
        _dwellExtraMs += 5000;
    }

    if (_newPacketCount < MAX_PACKETS) _newPacketCount++;
    _stateChanged = true;

    if (_log) {
        _log->printf("[RF BURST #%lu] %s MHz (%s) PEAK=%ddBm (+%ddB over flr %ddBm) DUR=%lums HITS=%u\r\n",
                     static_cast<unsigned long>(_totalPackets),
                     ch.freqMhz, ch.hint,
                     pkt.rssi, static_cast<int>(delta), static_cast<int>(ch.burstFloorSnap),
                     static_cast<unsigned long>(dur), static_cast<unsigned>(ch.burstHits));
    }
}

void LoRaScanner::flushOpenBursts() {
    for (uint8_t i = 0; i < 2; ++i) {
        if (_rfCh[i].inBurst) {
            emitRfBurst(i);
            _rfCh[i].inBurst = false;
        }
    }
}

void LoRaScanner::loop() {
    if (!_info.detected) return;

    if (_radioSleeping) {
        if (millis() - _radioSleepStartMs >= 6000UL) {
            _radioSleeping = false;
            // Wake LoRa-E5 from AT+LOWPOWER
            String resp;
            sendAT("AT", resp, 400, "+AT: OK");
            nextPreset();
        }
        return;
    }

    if (!_info.rxActive) return;

    if (isRfWatchPreset()) {
        uint32_t now = millis();
        if (now - _rfLastPollMs >= 65) {
            pollRfWatch();
        }
        // Finalize any burst whose tail has gone quiet (helpful in DUAL mode too)
        for (uint8_t i = 0; i < 2; ++i) {
            if (_rfCh[i].inBurst && (millis() - _rfCh[i].burstLastHighMs >= 320)) {
                emitRfBurst(i);
                _rfCh[i].inBurst = false;
            }
        }
    } else {
        while (Serial1.available()) {
            char c = static_cast<char>(Serial1.read());
            if (c == '\r') continue;
            if (c == '\n') {
                if (_rxLine.length() > 0) {
                    handleLine(_rxLine);
                    _rxLine = "";
                }
            } else if (_rxLine.length() < 320) {
                _rxLine += c;
            }
        }
    }

    if (_autoScan) {
        // Don't hop away right in the middle of an active RF burst
        bool busyBurst = isRfWatchPreset() && (_rfCh[0].inBurst || _rfCh[1].inBurst);
        uint32_t dwell = _ecoMode ? 3500UL : static_cast<uint32_t>(kPresets[_presetIdx].dwellMs);
        uint32_t target = dwell + _dwellExtraMs;
        if (!busyBurst && (millis() - _presetStartMs >= target)) {
            if (_ecoMode) {
                flushOpenBursts();
                // Duty-cycle: put LoRa-E5 into low-power sleep for 6s between listen windows
                String resp;
                sendAT("AT+LOWPOWER", resp, 400, nullptr);
                _info.rxActive = false;
                _radioSleeping = true;
                _radioSleepStartMs = millis();
                _stateChanged = true;
            } else {
                nextPreset();
            }
        }
    }
}

void LoRaScanner::handleLine(const String& line) {
    // Example: +TEST: LEN:23, RSSI:-84, SNR:7
    if (line.indexOf("+TEST: LEN:") >= 0) {
        int lenIdx = line.indexOf("LEN:");
        int rssiIdx = line.indexOf("RSSI:");
        int snrIdx = line.indexOf("SNR:");
        if (lenIdx >= 0 && rssiIdx >= 0 && snrIdx >= 0) {
            _pendingLen = static_cast<uint16_t>(line.substring(lenIdx + 4).toInt());
            _pendingRssi = static_cast<int16_t>(line.substring(rssiIdx + 5).toInt());
            _pendingSnr = static_cast<int8_t>(line.substring(snrIdx + 4).toInt());
            _hasPendingMeta = true;
        }
        return;
    }

    // Example: +TEST: RX "4011223344..."
    int rxIdx = line.indexOf("+TEST: RX \"");
    if (rxIdx >= 0) {
        int q1 = rxIdx + 11;
        int q2 = line.indexOf('"', q1);
        String hex = (q2 > q1) ? line.substring(q1, q2) : line.substring(q1);
        processReceivedPacket(hex);
    }
}

void LoRaScanner::decodeLoRaWAN(const uint8_t* buf, size_t len, LoRaPacket& pkt, char* extraOut, size_t extraSz) {
    strncpy(pkt.proto, "LW", sizeof(pkt.proto));
    if (len < 1) {
        strncpy(pkt.pktType, "SHORT", sizeof(pkt.pktType));
        snprintf(pkt.nodeId, sizeof(pkt.nodeId), "LEN:%u", static_cast<unsigned>(len));
        return;
    }

    uint8_t mtype = (buf[0] >> 5) & 0x07;
    static const char* kMTypes[8] = {
        "JoinReq", "JoinAcc", "UnconfUp", "UnconfDn",
        "ConfUp",  "ConfDn",  "RFU",      "Prop"
    };
    strncpy(pkt.pktType, kMTypes[mtype], sizeof(pkt.pktType) - 1);

    if (mtype == 0 && len >= 18) {
        // Join-Request: MHDR(1) + AppEUI(8 LE) + DevEUI(8 LE) + DevNonce(2)
        // Show last 4 bytes of DevEUI (MSB first)
        snprintf(pkt.nodeId, sizeof(pkt.nodeId), "EUI:%02X%02X%02X%02X",
                 buf[16], buf[15], buf[14], buf[13]);
        snprintf(extraOut, extraSz, "JoinReq");
    } else if ((mtype >= 2 && mtype <= 5) && len >= 8) {
        // Data frame: MHDR(1) + DevAddr(4 LE) + FCtrl(1) + FCnt(2 LE)
        snprintf(pkt.nodeId, sizeof(pkt.nodeId), "%02X%02X%02X%02X",
                 buf[4], buf[3], buf[2], buf[1]);
        uint16_t fcnt = static_cast<uint16_t>(buf[6]) | (static_cast<uint16_t>(buf[7]) << 8);
        snprintf(extraOut, extraSz, "FCnt:%u", fcnt);
    } else {
        snprintf(pkt.nodeId, sizeof(pkt.nodeId), "MHDR:%02X", buf[0]);
        extraOut[0] = '\0';
    }
}

void LoRaScanner::decodeMeshOrP2P(const uint8_t* buf, size_t len, PresetKind kind, LoRaPacket& pkt, char* extraOut, size_t extraSz) {
    strncpy(pkt.proto, (kind == PresetKind::MESHCORE) ? "MC" : (kind == PresetKind::MESH_BAND ? "MESH" : "P2P"),
            sizeof(pkt.proto) - 1);
    extraOut[0] = '\0';

    if (len < 2) {
        strncpy(pkt.pktType, "RAW", sizeof(pkt.pktType));
        snprintf(pkt.nodeId, sizeof(pkt.nodeId), "RAW:%uB", static_cast<unsigned>(len));
        return;
    }

    // Attempt MeshCore header decode (version bits 7..6 == 0, payload type bits 5..2, route bits 1..0)
    uint8_t hdr = buf[0];
    uint8_t ver = (hdr >> 6) & 0x03;
    uint8_t ptype = (hdr >> 2) & 0x0F;
    uint8_t route = hdr & 0x03;

    if ((kind == PresetKind::MESHCORE || kind == PresetKind::MESH_BAND) && ver == 0 && ptype <= 11) {
        static const char* kMcTypes[12] = {
            "REQ", "RESP", "TXT", "ACK", "ADVERT", "GRP_TXT",
            "GRP_DAT", "ANON", "PATH", "TRACE", "MULT", "RAW"
        };
        strncpy(pkt.pktType, kMcTypes[ptype], sizeof(pkt.pktType) - 1);

        // Skip optional 4-byte transport codes if route is T_FLOOD (0) or T_DIRECT (3)
        size_t pos = 1;
        if (route == 0 || route == 3) pos += 4;
        if (pos < len) {
            uint8_t pathLen = buf[pos++];
            pos += pathLen;
        }
        if (ptype == 4 && pos + 4 <= len) {
            // MeshCore ADVERT: 32B Ed25519 pubkey + 4B timestamp + 64B signature + appdata
            snprintf(pkt.nodeId, sizeof(pkt.nodeId), "MC:%02X%02X%02X%02X",
                     buf[pos], buf[pos + 1], buf[pos + 2], buf[pos + 3]);
            // Appdata starts at pos + 100: 1B flags, optional 8B lat/lon (0x10),
            // optional 2B feat1 (0x20), optional 2B feat2 (0x40), then optional name (0x80).
            if (pos + 101 < len) {
                uint8_t flags = buf[pos + 100];
                size_t nameOff = pos + 101;
                if (flags & 0x10) nameOff += 8;
                if (flags & 0x20) nameOff += 2;
                if (flags & 0x40) nameOff += 2;
                if ((flags & 0x80) && nameOff < len) {
                    size_t nameLen = 0;
                    while (nameOff + nameLen < len && nameLen < extraSz - 1) {
                        char ch = static_cast<char>(buf[nameOff + nameLen]);
                        if (ch >= 32 && ch <= 126) {
                            extraOut[nameLen++] = ch;
                        } else {
                            break;
                        }
                    }
                    extraOut[nameLen] = '\0';
                }
            }
            return;
        }
        if (pos + 2 <= len) {
            snprintf(pkt.nodeId, sizeof(pkt.nodeId), "M:%02X%02X%02X",
                     hdr, buf[pos], buf[pos + 1]);
            return;
        }
    }

    // Generic raw/P2P fallback
    strncpy(pkt.pktType, "RAW", sizeof(pkt.pktType));
    if (len >= 4) {
        snprintf(pkt.nodeId, sizeof(pkt.nodeId), "%02X%02X%02X%02X", buf[0], buf[1], buf[2], buf[3]);
    } else {
        snprintf(pkt.nodeId, sizeof(pkt.nodeId), "%02X%02X", buf[0], buf[1]);
    }
}

void LoRaScanner::upsertNode(const LoRaPacket& pkt, const char* extra) {
    int match = -1;
    for (uint8_t i = 0; i < _nodeCount; ++i) {
        if (_nodes[i].active && strcmp(_nodes[i].nodeId, pkt.nodeId) == 0 && strcmp(_nodes[i].proto, pkt.proto) == 0) {
            match = i;
            break;
        }
    }
    if (match < 0) {
        if (_nodeCount < MAX_NODES) {
            match = _nodeCount++;
        } else {
            // Replace oldest node
            uint32_t oldest = UINT32_MAX;
            match = 0;
            for (uint8_t i = 0; i < MAX_NODES; ++i) {
                if (_nodes[i].lastSeenMs < oldest) {
                    oldest = _nodes[i].lastSeenMs;
                    match = i;
                }
            }
        }
        _nodes[match] = DiscoveredNode{};
        _nodes[match].active = true;
        strncpy(_nodes[match].nodeId, pkt.nodeId, sizeof(_nodes[match].nodeId) - 1);
        strncpy(_nodes[match].proto, pkt.proto, sizeof(_nodes[match].proto) - 1);
        _nodes[match].bestRssi = pkt.rssi;
    }

    DiscoveredNode& n = _nodes[match];
    strncpy(n.lastType, pkt.pktType, sizeof(n.lastType) - 1);
    if (extra && extra[0] != '\0') {
        strncpy(n.extra, extra, sizeof(n.extra) - 1);
    }
    n.lastPresetIdx = pkt.presetIdx;
    n.lastRssi = pkt.rssi;
    if (pkt.rssi > n.bestRssi) n.bestRssi = pkt.rssi;
    n.lastSnr = pkt.snr;
    n.count++;
    n.lastSeenMs = pkt.timestampMs;
}

void LoRaScanner::processReceivedPacket(const String& hexStr) {
    uint8_t buf[256];
    size_t decodedLen = hexToBytes(hexStr, buf, sizeof(buf));

    LoRaPacket pkt{};
    pkt.timestampMs = millis();
    pkt.presetIdx = _presetIdx;
    pkt.rssi = _hasPendingMeta ? _pendingRssi : 0;
    pkt.snr = _hasPendingMeta ? _pendingSnr : 0;
    pkt.len = _hasPendingMeta && _pendingLen > 0 ? _pendingLen : static_cast<uint16_t>(decodedLen);
    _hasPendingMeta = false;

    hexStr.substring(0, sizeof(pkt.rawHex) - 1).toCharArray(pkt.rawHex, sizeof(pkt.rawHex));

    char extra[20] = "";
    const LoRaPreset& p = kPresets[_presetIdx];
    if (p.kind == PresetKind::LORAWAN) {
        decodeLoRaWAN(buf, decodedLen, pkt, extra, sizeof(extra));
    } else {
        decodeMeshOrP2P(buf, decodedLen, p.kind, pkt, extra, sizeof(extra));
    }

    // Build printable preview (ASCII if mostly printable, else hex prefix)
    size_t printable = 0;
    size_t checkLen = decodedLen < 24 ? decodedLen : 24;
    for (size_t i = 0; i < checkLen; ++i) {
        if (buf[i] >= 32 && buf[i] <= 126) printable++;
    }
    if (checkLen >= 4 && printable * 4 >= checkLen * 3) {
        size_t outLen = decodedLen < sizeof(pkt.preview) - 1 ? decodedLen : sizeof(pkt.preview) - 1;
        for (size_t i = 0; i < outLen; ++i) {
            pkt.preview[i] = (buf[i] >= 32 && buf[i] <= 126) ? static_cast<char>(buf[i]) : '.';
        }
        pkt.preview[outLen] = '\0';
    } else if (extra[0] != '\0') {
        strncpy(pkt.preview, extra, sizeof(pkt.preview) - 1);
    } else {
        hexStr.substring(0, sizeof(pkt.preview) - 1).toCharArray(pkt.preview, sizeof(pkt.preview));
    }

    _packets[_packetHead] = pkt;
    _packetHead = (_packetHead + 1) % MAX_PACKETS;
    if (_packetCount < MAX_PACKETS) _packetCount++;
    _totalPackets++;
    _presetHits[_presetIdx]++;

    upsertNode(pkt, extra);

    // Extend dwell on active channel during auto-scan so we catch replies/bursts
    if (_autoScan && _dwellExtraMs < 10000) {
        _dwellExtraMs += 5000;
    }

    if (_newPacketCount < MAX_PACKETS) _newPacketCount++;
    _stateChanged = true;

    if (_log) {
        _log->printf("[PKT #%lu] %s (%s MHz %s/%s) %s %s ID=%s RSSI=%ddBm SNR=%ddB LEN=%u HEX=%s\r\n",
                     static_cast<unsigned long>(_totalPackets),
                     p.shortName, p.freqMhz, p.sf, p.bw,
                     pkt.proto, pkt.pktType, pkt.nodeId,
                     pkt.rssi, pkt.snr, pkt.len, pkt.rawHex);
    }
}

const LoRaPacket& LoRaScanner::packetNewest(uint8_t offsetFromNewest) const {
    int idx = static_cast<int>(_packetHead) - 1 - static_cast<int>(offsetFromNewest);
    while (idx < 0) idx += MAX_PACKETS;
    return _packets[idx % MAX_PACKETS];
}

void LoRaScanner::printReport(Stream& out) const {
    out.println("=== LORA-E5 MODULE TEST ===");
    if (!_info.detected) {
        out.printf("Status:    NOT DETECTED (%s)\r\n", _info.lastError);
        return;
    }
    out.printf("Status:    OK (Serial1 @ %lu baud)\r\n", static_cast<unsigned long>(_info.baud));
    out.printf("Firmware:  %s\r\n", _info.version[0] ? _info.version : "n/a");
    out.printf("DevEUI:    %s\r\n", _info.devEui[0] ? _info.devEui : "n/a");
    out.printf("AppEUI:    %s\r\n", _info.appEui[0] ? _info.appEui : "n/a");
    out.printf("DevAddr:   %s\r\n", _info.devAddr[0] ? _info.devAddr : "n/a");
    if (_info.tempStr[0]) out.printf("Temp:      %s\r\n", _info.tempStr);
    if (_info.vddStr[0])  out.printf("VDD:       %s\r\n", _info.vddStr);
    out.printf("Test Mode: %s | RFCFG: %s | RX: %s\r\n",
               _info.testModeOk ? "OK" : "FAIL",
               _info.rfCfgOk ? "OK" : "FAIL",
               _info.rxActive ? "LISTENING" : "IDLE");
    out.printf("BW 62.5k:  %s (MeshCore UK Narrow)\r\n",
               _info.bw62Supported ? "SUPPORTED" : "NOT SUPPORTED (RSSI energy scan active)");
    out.printf("Mesh RF:   869.525=%ddBm(flr %d pk %d th %d) | 869.618=%ddBm(flr %d pk %d th %d)\r\n",
               _info.meshEuRssi, _rfCh[0].floorRssi, _info.meshEuPeakRssi, rfThreshold(0),
               _info.meshUkRssi, _rfCh[1].floorRssi, _info.meshUkPeakRssi, rfThreshold(1));
    out.printf("RF Margin: +%udB above floor (bursts: .525=%lu, .618=%lu)\r\n",
               static_cast<unsigned>(_rfMarginDb),
               static_cast<unsigned long>(_rfCh[0].burstCount),
               static_cast<unsigned long>(_rfCh[1].burstCount));
    const LoRaPreset& p = kPresets[_presetIdx];
    out.printf("Channel:   [%u] %s (%s MHz %s BW%s %s) [%s%s]\r\n",
               _presetIdx, p.shortName, p.freqMhz, p.sf, p.bw,
               p.kind == PresetKind::RF_WATCH ? "RF-ENERGY" : (p.netPublic ? "Sync 0x34" : "Sync 0x12"),
               _autoScan ? "AUTO-SCAN" : "HOLD",
               _ecoMode ? " ECO" : "");
    out.printf("Activity:  %lu packets, %u unique nodes\r\n",
               static_cast<unsigned long>(_totalPackets), _nodeCount);
}

void LoRaScanner::printNodes(Stream& out) const {
    out.printf("=== DISCOVERED NODES (%u) ===\r\n", _nodeCount);
    if (_nodeCount == 0) {
        out.println("(none yet)");
        return;
    }
    uint32_t now = millis();
    for (uint8_t i = 0; i < _nodeCount; ++i) {
        const DiscoveredNode& n = _nodes[i];
        if (!n.active) continue;
        uint32_t ageS = (now - n.lastSeenMs) / 1000;
        out.printf("  %2u) %-4s %-14s %-8s hits=%-3lu rssi=%4d(best %4d) snr=%3d age=%lus %s\r\n",
                   i + 1, n.proto, n.nodeId, n.lastType,
                   static_cast<unsigned long>(n.count),
                   n.lastRssi, n.bestRssi, n.lastSnr,
                   static_cast<unsigned long>(ageS),
                   n.extra);
    }
}
