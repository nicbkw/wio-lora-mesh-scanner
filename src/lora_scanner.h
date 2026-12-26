#pragma once
#include <Arduino.h>

enum class PresetKind : uint8_t {
    LORAWAN,
    MESHCORE,
    MESH_BAND,
    P2P,
    RF_WATCH
};

struct RfChannelWatch {
    static constexpr uint8_t HIST_LEN = 48;

    const char* freqMhz = "";
    const char* shortTag = "";    // e.g. "RF:869.525"
    const char* hint = "";        // e.g. "Mesh EU"
    int16_t lastRssi = -120;
    int16_t floorRssi = -112;
    int16_t floorQ4 = -112 * 16;
    bool floorInit = false;
    int16_t peakRssi = -120;
    uint32_t sampleCount = 0;
    uint32_t burstCount = 0;

    bool inBurst = false;
    uint32_t burstStartMs = 0;
    uint32_t burstLastHighMs = 0;
    int16_t burstPeakRssi = -120;
    int16_t burstFloorSnap = -112;
    uint16_t burstHits = 0;

    int8_t history[HIST_LEN] = {};
    uint8_t histHead = 0;
    uint8_t histCount = 0;
};

struct LoRaPreset {
    const char* shortName;
    const char* label;
    const char* freqMhz;
    const char* sf;
    const char* bw;       // "125", "250", "500", "62.5"
    uint8_t txPr;
    uint8_t rxPr;
    bool netPublic;       // true = 0x34 (LoRaWAN), false = 0x12 (Private/Mesh)
    uint16_t dwellMs;     // Auto-scan dwell time
    PresetKind kind;
};

struct LoRaPacket {
    uint32_t timestampMs = 0;
    uint8_t presetIdx = 0;
    int16_t rssi = 0;
    int8_t snr = 0;
    uint16_t len = 0;
    char proto[8] = "";       // "LW", "MC", "MESH", "P2P"
    char pktType[12] = "";    // "UnconfUp", "JoinReq", "ADVERT", "TXT", etc.
    char nodeId[20] = "";     // DevAddr / PubKey prefix / label
    char preview[36] = "";    // Short hex or ASCII snippet
    char rawHex[128] = "";    // Truncated raw hex payload
};

struct DiscoveredNode {
    bool active = false;
    char nodeId[20] = "";
    char proto[8] = "";
    char lastType[12] = "";
    char extra[20] = "";      // e.g. MeshCore advert name or FCnt
    uint8_t lastPresetIdx = 0;
    int16_t lastRssi = 0;
    int16_t bestRssi = -200;
    int8_t lastSnr = 0;
    uint32_t count = 0;
    uint32_t lastSeenMs = 0;
};

struct LoRaInfo {
    bool detected = false;
    uint32_t baud = 0;
    char version[32] = "";
    char devAddr[24] = "";
    char devEui[32] = "";
    char appEui[32] = "";
    char tempStr[16] = "";
    char vddStr[16] = "";
    bool testModeOk = false;
    bool rfCfgOk = false;
    bool rxActive = false;
    bool bw62Supported = false;
    int16_t lastChannelRssi = -120;
    int16_t meshUkRssi = -120;        // 869.618 MHz (MeshCore UK Narrow) RF energy
    int16_t meshUkPeakRssi = -120;
    int16_t meshEuRssi = -120;        // 869.525 MHz (Meshtastic EU_868 / MeshCore Wide) RF energy
    int16_t meshEuPeakRssi = -120;
    char lastError[48] = "";
};

class LoRaScanner {
public:
    static constexpr uint8_t MAX_PACKETS = 32;
    static constexpr uint8_t MAX_NODES = 32;

    bool begin(Stream* logOut = nullptr);
    void setAtHooks(void (*beforeAt)(), void (*afterAt)()) {
        _beforeAt = beforeAt;
        _afterAt = afterAt;
    }
    void loop();

    // Controls
    void setAutoScan(bool enable);
    bool isAutoScan() const { return _autoScan; }
    void setEcoMode(bool enable);
    bool isEcoMode() const { return _ecoMode; }
    bool isRadioSleeping() const { return _radioSleeping; }
    void nextPreset();
    void prevPreset();
    void selectPreset(uint8_t idx);
    bool selectRfWatch(const char* target); // "dual", "eu"/"869.525", "uk"/"869.618"
    void setRfMarginDb(uint8_t db);
    uint8_t rfMarginDb() const { return _rfMarginDb; }
    void resetRfStats();
    void clearHistory();
    void sendRawAT(const char* cmd, Stream& out);

    // State accessors
    const LoRaInfo& info() const { return _info; }
    uint8_t presetCount() const;
    const LoRaPreset& preset(uint8_t idx) const;
    const LoRaPreset& currentPreset() const;
    uint8_t currentPresetIndex() const { return _presetIdx; }
    bool isRfWatchPreset() const;
    bool isRfDualPreset() const;
    uint8_t activeRfWatchChannel() const;
    const RfChannelWatch& rfChannel(uint8_t chIdx) const { return _rfCh[chIdx & 1]; }
    int16_t rfThreshold(uint8_t chIdx) const;
    bool isPresetSupported(uint8_t idx) const;
    uint32_t presetHits(uint8_t idx) const;
    float dwellProgress() const;

    uint32_t totalPackets() const { return _totalPackets; }
    uint8_t packetCount() const { return _packetCount; }
    const LoRaPacket& packetNewest(uint8_t offsetFromNewest) const;

    uint8_t nodeCount() const { return _nodeCount; }
    const DiscoveredNode& node(uint8_t idx) const { return _nodes[idx]; }

    uint8_t consumeNewPacketCount() {
        uint8_t c = _newPacketCount;
        _newPacketCount = 0;
        return c;
    }
    bool consumePacketFlag() {
        return consumeNewPacketCount() > 0;
    }
    bool consumeStateChanged() {
        bool f = _stateChanged;
        _stateChanged = false;
        return f;
    }

    void printReport(Stream& out) const;
    void printNodes(Stream& out) const;

private:
    bool sendAT(const char* cmd, String& resp, uint32_t timeoutMs = 800, const char* expect = nullptr);
    bool measureRssiFast(const char* freqMhz, int16_t& outRssi);
    int16_t measureRssi(const char* freqMhz);
    void initRfChannels();
    void pollRfWatch();
    void feedRfSample(uint8_t chIdx, int16_t rssi);
    void emitRfBurst(uint8_t chIdx);
    void flushOpenBursts();
    void drainInput();
    bool applyCurrentPreset();
    void handleLine(const String& line);
    void processReceivedPacket(const String& hexStr);
    void decodeLoRaWAN(const uint8_t* buf, size_t len, LoRaPacket& pkt, char* extraOut, size_t extraSz);
    void decodeMeshOrP2P(const uint8_t* buf, size_t len, PresetKind kind, LoRaPacket& pkt, char* extraOut, size_t extraSz);
    void upsertNode(const LoRaPacket& pkt, const char* extra);
    uint8_t findNextSupported(uint8_t startIdx, int8_t dir) const;

    Stream* _log = nullptr;
    void (*_beforeAt)() = nullptr;
    void (*_afterAt)() = nullptr;
    LoRaInfo _info;

    uint8_t _presetIdx = 0;
    bool _autoScan = true;
    bool _ecoMode = false;
    bool _radioSleeping = false;
    uint32_t _radioSleepStartMs = 0;
    uint32_t _presetStartMs = 0;
    uint32_t _dwellExtraMs = 0;

    // Pending RX metadata from "+TEST: LEN:..., RSSI:..., SNR:..."
    bool _hasPendingMeta = false;
    uint16_t _pendingLen = 0;
    int16_t _pendingRssi = 0;
    int8_t _pendingSnr = 0;

    String _rxLine;

    LoRaPacket _packets[MAX_PACKETS];
    uint8_t _packetHead = 0;
    uint8_t _packetCount = 0;
    uint32_t _totalPackets = 0;

    DiscoveredNode _nodes[MAX_NODES];
    uint8_t _nodeCount = 0;

    uint32_t _presetHits[16] = {0};
    bool _presetSupported[16] = {false};

    // Fast RF Burst / Energy Watcher state (ch 0 = 869.525 MHz, ch 1 = 869.618 MHz)
    RfChannelWatch _rfCh[2];
    uint8_t _rfMarginDb = 8;
    uint32_t _rfLastPollMs = 0;
    uint8_t _rfDualToggle = 0;

    uint8_t _newPacketCount = 0;
    bool _stateChanged = true;
};
