#pragma once
#include <Arduino.h>
#include <TFT_eSPI.h>
#include "battery.h"
#include "lora_scanner.h"
#include "gnss.h"
#include "sd_logger.h"

enum class UiTab : uint8_t {
    ACTIVITY = 0,
    NODES = 1,
    STATUS = 2
};

class AppUI {
public:
    AppUI() : _spr(&_tft) {}
    void begin();
    void setTab(UiTab tab);
    UiTab tab() const { return _tab; }
    void scrollUp();
    void scrollDown(uint8_t maxItems);
    void render(const BatteryMonitor& bat, const LoRaScanner& lora, const GnssMonitor& gnss, const SdLogger& sd, bool forceFull = false);
    void showSplash(const char* line1, const char* line2);

    // Power-saving display sleep
    void sleep();
    void wake();
    bool isAsleep() const { return _asleep; }
    void touchActivity();
    void setAutoSleepSec(uint16_t sec) { _autoSleepMs = static_cast<uint32_t>(sec) * 1000UL; }
    uint16_t autoSleepSec() const { return static_cast<uint16_t>(_autoSleepMs / 1000UL); }
    void checkAutoSleep();

private:
    void drawHeader(const BatteryMonitor& bat, const LoRaScanner& lora);
    void drawFooter(const LoRaScanner& lora, const SdLogger& sd);
    void drawActivityTab(const LoRaScanner& lora);
    void drawRfSparkline(int x, int y, int w, int h, const RfChannelWatch& ch, int16_t threshold);
    void drawNodesTab(const LoRaScanner& lora);
    void drawStatusTab(const BatteryMonitor& bat, const LoRaScanner& lora, const GnssMonitor& gnss, const SdLogger& sd);
    uint16_t rssiColor(int16_t rssi) const;

    TFT_eSPI _tft;
    TFT_eSprite _spr;
    bool _hasSprite = false;
    UiTab _tab = UiTab::ACTIVITY;
    int _scroll = 0;
    uint32_t _lastRenderMs = 0;
    bool _asleep = false;
    uint32_t _lastActivityMs = 0;
    uint32_t _autoSleepMs = 20000; // Auto-sleep LCD after 20s inactivity
};
