#include "ui.h"

static constexpr int SCREEN_W = 320;
static constexpr int SCREEN_H = 240;
static constexpr int HEADER_H = 26;
static constexpr int FOOTER_H = 18;
static constexpr int BODY_Y = HEADER_H;
static constexpr int BODY_H = SCREEN_H - HEADER_H - FOOTER_H;

// Crisp RGB332-safe palette for 8-bit double-buffered sprite (zero flicker)
static constexpr uint16_t COL_BG      = TFT_BLACK;
static constexpr uint16_t COL_BAR     = 0x000F; // deep navy
static constexpr uint16_t COL_CARD    = 0x2104; // dark gray
static constexpr uint16_t COL_BORDER  = 0x4228; // mid gray
static constexpr uint16_t COL_MUTED   = 0xB596; // light gray
static constexpr uint16_t COL_ACCENT  = TFT_CYAN;
static constexpr uint16_t COL_GOOD    = TFT_GREEN;
static constexpr uint16_t COL_WARN    = TFT_ORANGE;
static constexpr uint16_t COL_BAD     = TFT_RED;

void AppUI::begin() {
    _tft.begin();
    _tft.setRotation(3);
    _tft.fillScreen(COL_BG);
    pinMode(LCD_BACKLIGHT, OUTPUT);
    digitalWrite(LCD_BACKLIGHT, HIGH);
    _asleep = false;
    _lastActivityMs = millis();

    // Full-screen 8-bit off-screen framebuffer (76.8 KB out of 192 KB RAM) -> zero flicker
    _spr.setColorDepth(8);
    _hasSprite = (_spr.createSprite(SCREEN_W, SCREEN_H) != nullptr);
}

void AppUI::touchActivity() {
    _lastActivityMs = millis();
}

void AppUI::sleep() {
    if (_asleep) return;
    digitalWrite(LCD_BACKLIGHT, LOW);
    _tft.writecommand(0x28); // ILI9341 DISPOFF
    _tft.writecommand(0x10); // ILI9341 SLPIN
    _asleep = true;
}

void AppUI::wake() {
    _lastActivityMs = millis();
    if (!_asleep) return;
    _tft.writecommand(0x11); // ILI9341 SLPOUT
    delay(120);
    _tft.writecommand(0x29); // ILI9341 DISPON
    _asleep = false;
    _lastRenderMs = 0;
    digitalWrite(LCD_BACKLIGHT, HIGH);
}

void AppUI::checkAutoSleep() {
    if (!_asleep && _autoSleepMs > 0 && (millis() - _lastActivityMs >= _autoSleepMs)) {
        sleep();
    }
}

void AppUI::showSplash(const char* line1, const char* line2) {
    if (_hasSprite) {
        _spr.fillSprite(COL_BG);
        _spr.setTextDatum(MC_DATUM);
        _spr.setTextColor(COL_ACCENT, COL_BG);
        _spr.setTextSize(2);
        _spr.drawString("WIO LORA & MESH", SCREEN_W / 2, 85);
        _spr.setTextColor(TFT_WHITE, COL_BG);
        _spr.setTextSize(1);
        _spr.drawString(line1, SCREEN_W / 2, 122, 2);
        _spr.setTextColor(COL_MUTED, COL_BG);
        _spr.drawString(line2, SCREEN_W / 2, 148, 2);
        _spr.setTextDatum(TL_DATUM);
        _spr.pushSprite(0, 0);
    } else {
        _tft.fillScreen(COL_BG);
        _tft.setTextDatum(MC_DATUM);
        _tft.setTextColor(COL_ACCENT, COL_BG);
        _tft.setTextSize(2);
        _tft.drawString("WIO LORA & MESH", SCREEN_W / 2, 85);
        _tft.setTextColor(TFT_WHITE, COL_BG);
        _tft.setTextSize(1);
        _tft.drawString(line1, SCREEN_W / 2, 122, 2);
        _tft.setTextColor(COL_MUTED, COL_BG);
        _tft.drawString(line2, SCREEN_W / 2, 148, 2);
        _tft.setTextDatum(TL_DATUM);
    }
}

void AppUI::setTab(UiTab tab) {
    if (_tab != tab) {
        _tab = tab;
        _scroll = 0;
    }
}

void AppUI::scrollUp() {
    if (_scroll > 0) _scroll--;
}

void AppUI::scrollDown(uint8_t maxItems) {
    if (_scroll + 1 < maxItems) _scroll++;
}

uint16_t AppUI::rssiColor(int16_t rssi) const {
    if (rssi >= -85) return COL_GOOD;
    if (rssi >= -105) return TFT_YELLOW;
    if (rssi >= -118) return COL_WARN;
    return COL_BAD;
}

void AppUI::drawHeader(const BatteryMonitor& bat, const LoRaScanner& lora) {
    _spr.fillRect(0, 0, SCREEN_W, HEADER_H, COL_BAR);
    _spr.drawFastHLine(0, HEADER_H - 1, SCREEN_W, COL_BORDER);

    // Left: Tab pill
    const char* tabName = (_tab == UiTab::ACTIVITY) ? "FEED" : (_tab == UiTab::NODES ? "NODES" : "SYS");
    _spr.fillRoundRect(4, 4, 46, 18, 3, COL_ACCENT);
    _spr.setTextColor(TFT_BLACK, COL_ACCENT);
    _spr.setTextSize(1);
    _spr.setTextDatum(MC_DATUM);
    _spr.drawString(tabName, 27, 13);
    _spr.setTextDatum(TL_DATUM);

    // Center: LoRa status badge
    if (!lora.info().detected) {
        _spr.setTextColor(COL_BAD, COL_BAR);
        _spr.drawString("LoRa: NO MODULE", 56, 9);
    } else {
        uint16_t dotCol = lora.info().rxActive ? ((millis() / 800) % 2 ? COL_GOOD : TFT_DARKGREEN) : COL_WARN;
        _spr.fillCircle(60, 13, 4, dotCol);
        _spr.setTextColor(TFT_WHITE, COL_BAR);
        char buf[28];
        snprintf(buf, sizeof(buf), "%s %s",
                 lora.currentPreset().shortName,
                 lora.isAutoScan() ? "[A]" : "[H]");
        _spr.drawString(buf, 69, 9);
    }

    // Right: Battery icon + % + voltage
    const BatteryState& bs = bat.state();
    if (!bs.detected) {
        _spr.setTextColor(COL_MUTED, COL_BAR);
        _spr.setTextDatum(TR_DATUM);
        _spr.drawString("BAT:N/A", SCREEN_W - 6, 9);
        _spr.setTextDatum(TL_DATUM);
    } else {
        uint16_t bcol = bs.isCharging ? COL_ACCENT : (bs.soc > 30 ? COL_GOOD : (bs.soc > 15 ? COL_WARN : COL_BAD));
        int bx = SCREEN_W - 26;
        int by = 7;
        _spr.drawRect(bx, by, 20, 12, TFT_WHITE);
        _spr.fillRect(bx + 20, by + 3, 2, 6, TFT_WHITE);
        int fillW = (bs.soc * 16) / 100;
        if (fillW > 16) fillW = 16;
        if (fillW > 0) _spr.fillRect(bx + 2, by + 2, fillW, 8, bcol);

        char btxt[20];
        snprintf(btxt, sizeof(btxt), "%u%%%s %.2fV",
                 bs.soc, bs.isCharging ? "+" : "", bs.voltageMv / 1000.0f);
        _spr.setTextColor(bcol, COL_BAR);
        _spr.setTextDatum(TR_DATUM);
        _spr.drawString(btxt, bx - 4, 9);
        _spr.setTextDatum(TL_DATUM);
    }
}

void AppUI::drawFooter(const LoRaScanner& lora, const SdLogger& sd) {
    int y = SCREEN_H - FOOTER_H;
    _spr.fillRect(0, y, SCREEN_W, FOOTER_H, COL_BAR);
    _spr.drawFastHLine(0, y, SCREEN_W, COL_BORDER);
    _spr.setTextSize(1);
    _spr.setTextColor(COL_MUTED, COL_BAR);
    char fbuf[64];
    if (_tab == UiTab::STATUS) {
        snprintf(fbuf, sizeof(fbuf), "<GPS >%s ^Off (*)%s",
                 lora.isEcoMode() ? "Norm" : "Eco",
                 sd.state().mounted ? "LogWP" : "SD");
    } else {
        snprintf(fbuf, sizeof(fbuf), "[A]Feed [B]Nodes [C]Sys | </>Ch (*)%s",
                 lora.isAutoScan() ? "Hold" : "Scan");
    }
    _spr.drawString(fbuf, 6, y + 5);

    // Right side of footer: SD status pill
    _spr.setTextDatum(TR_DATUM);
    if (sd.state().mounted) {
        char sdbuf[20];
        snprintf(sdbuf, sizeof(sdbuf), "SD:%lu",
                 static_cast<unsigned long>(sd.state().packetsLogged + sd.state().eventsLogged));
        _spr.setTextColor(COL_GOOD, COL_BAR);
        _spr.drawString(sdbuf, SCREEN_W - 6, y + 5);
    } else {
        _spr.setTextColor(COL_WARN, COL_BAR);
        _spr.drawString("NO SD", SCREEN_W - 6, y + 5);
    }
    _spr.setTextDatum(TL_DATUM);
}

void AppUI::drawRfSparkline(int x, int y, int w, int h, const RfChannelWatch& ch, int16_t threshold) {
    uint16_t borderCol = ch.inBurst ? COL_GOOD : COL_BORDER;
    _spr.fillRoundRect(x, y, w, h, 3, COL_CARD);
    _spr.drawRoundRect(x, y, w, h, 3, borderCol);

    // Top mini-header inside sparkline box
    _spr.setTextSize(1);
    char lbl[32];
    snprintf(lbl, sizeof(lbl), "%s %ddB", ch.freqMhz, static_cast<int>(ch.lastRssi));
    _spr.setTextColor(ch.inBurst ? COL_GOOD : TFT_WHITE, COL_CARD);
    _spr.drawString(lbl, x + 4, y + 3);

    _spr.setTextDatum(TR_DATUM);
    if (ch.inBurst) {
        _spr.setTextColor(COL_GOOD, COL_CARD);
        _spr.drawString("BURST!", x + w - 4, y + 3);
    } else {
        char pk[20];
        snprintf(pk, sizeof(pk), "pk%d", static_cast<int>(ch.peakRssi));
        _spr.setTextColor(COL_MUTED, COL_CARD);
        _spr.drawString(pk, x + w - 4, y + 3);
    }
    _spr.setTextDatum(TL_DATUM);

    // Plot area: map RSSI [-122 .. -40] dBm -> [0 .. plotH]
    const int plotX = x + 4;
    const int plotY = y + 13;
    const int plotW = w - 8;
    const int plotH = h - 16;
    if (plotW <= 4 || plotH <= 4) return;

    auto rssiToH = [&](int16_t r) -> int {
        int clamped = r;
        if (clamped < -122) clamped = -122;
        if (clamped > -40) clamped = -40;
        return ((clamped + 122) * plotH) / 82;
    };

    // Draw bars from oldest to newest
    const int barStep = (plotW >= 240) ? 6 : 4;
    const int barW = barStep - 1;
    int maxBars = plotW / barStep;
    if (maxBars > RfChannelWatch::HIST_LEN) maxBars = RfChannelWatch::HIST_LEN;
    int count = ch.histCount < maxBars ? ch.histCount : maxBars;

    for (int i = 0; i < count; ++i) {
        // Oldest of the visible slice first
        int histIdx = static_cast<int>(ch.histHead) - count + i;
        while (histIdx < 0) histIdx += RfChannelWatch::HIST_LEN;
        histIdx %= RfChannelWatch::HIST_LEN;
        int16_t val = ch.history[histIdx];
        int bh = rssiToH(val);
        if (bh < 1) bh = 1;
        int bx = plotX + (maxBars - count + i) * barStep;
        int by = plotY + plotH - bh;
        uint16_t col = (val >= threshold) ? COL_GOOD : rssiColor(val);
        _spr.fillRect(bx, by, barW, bh, col);
    }

    // Horizontal threshold guide line (dotted)
    int thH = rssiToH(threshold);
    int thY = plotY + plotH - thH;
    if (thY >= plotY && thY < plotY + plotH) {
        for (int dx = 0; dx < plotW; dx += 4) {
            _spr.drawFastHLine(plotX + dx, thY, 2, COL_WARN);
        }
    }
}

void AppUI::drawActivityTab(const LoRaScanner& lora) {
    _spr.fillRect(0, BODY_Y, SCREEN_W, BODY_H, COL_BG);

    int y = BODY_Y + 4;
    _spr.fillRoundRect(4, y, SCREEN_W - 8, 34, 4, COL_CARD);
    _spr.drawRoundRect(4, y, SCREEN_W - 8, 34, 4, COL_BORDER);

    _spr.setTextSize(1);
    if (!lora.info().detected) {
        _spr.setTextColor(COL_BAD, COL_CARD);
        _spr.drawString("LoRa-E5 not detected on Serial1", 12, y + 6);
        _spr.setTextColor(COL_MUTED, COL_CARD);
        _spr.drawString("Check LoRa Chassis seating & antenna", 12, y + 20);
        return;
    }

    const LoRaPreset& p = lora.currentPreset();
    const bool isRfWatch = lora.isRfWatchPreset();
    char line1[56];
    char line2[56];

    if (isRfWatch) {
        if (lora.isRfDualPreset()) {
            const RfChannelWatch& eu = lora.rfChannel(0);
            const RfChannelWatch& uk = lora.rfChannel(1);
            snprintf(line1, sizeof(line1), "RF WATCH  869.525 + 869.618  +%udB",
                     static_cast<unsigned>(lora.rfMarginDb()));
            snprintf(line2, sizeof(line2), "Flr:%d/%d  Bursts:%lu/%lu  %s",
                     static_cast<int>(eu.floorRssi), static_cast<int>(uk.floorRssi),
                     static_cast<unsigned long>(eu.burstCount),
                     static_cast<unsigned long>(uk.burstCount),
                     lora.isAutoScan() ? "SCAN" : "HOLD");
        } else {
            uint8_t chIdx = lora.activeRfWatchChannel();
            const RfChannelWatch& ch = lora.rfChannel(chIdx);
            snprintf(line1, sizeof(line1), "RF WATCH  %s MHz (%s)  Th:%d",
                     ch.freqMhz, ch.hint, static_cast<int>(lora.rfThreshold(chIdx)));
            snprintf(line2, sizeof(line2), "Now:%d Flr:%d Pk:%d B:%lu %s",
                     static_cast<int>(ch.lastRssi), static_cast<int>(ch.floorRssi),
                     static_cast<int>(ch.peakRssi), static_cast<unsigned long>(ch.burstCount),
                     lora.isAutoScan() ? "SCAN" : "HOLD");
        }
    } else {
        snprintf(line1, sizeof(line1), "%s MHz  %s  BW%s  Sync:%s",
                 p.freqMhz, p.sf, p.bw, p.netPublic ? "0x34" : "0x12");
        snprintf(line2, sizeof(line2), "Mode:%s RF:%ddBm Pkts:%lu N:%u",
                 lora.isAutoScan() ? "SCAN" : "HOLD",
                 lora.info().lastChannelRssi,
                 static_cast<unsigned long>(lora.totalPackets()),
                 lora.nodeCount());
    }

    _spr.setTextColor(isRfWatch ? COL_WARN : COL_ACCENT, COL_CARD);
    _spr.drawString(line1, 10, y + 5);
    _spr.setTextColor(TFT_WHITE, COL_CARD);
    _spr.drawString(line2, 10, y + 18);

    // Dwell progress bar
    int barX = 10, barY = y + 29, barW = SCREEN_W - 20;
    _spr.drawFastHLine(barX, barY, barW, COL_BORDER);
    if (lora.isAutoScan()) {
        int pw = static_cast<int>(lora.dwellProgress() * barW);
        if (pw > 0) _spr.fillRect(barX, barY, pw, 2, isRfWatch ? COL_WARN : COL_ACCENT);
    } else {
        _spr.fillRect(barX, barY, barW, 2, COL_GOOD);
    }

    int listY = y + 40;
    if (isRfWatch) {
        const int meterH = 38;
        if (lora.isRfDualPreset()) {
            const int halfW = (SCREEN_W - 12) / 2;
            drawRfSparkline(4, y + 37, halfW, meterH, lora.rfChannel(0), lora.rfThreshold(0));
            drawRfSparkline(4 + halfW + 4, y + 37, halfW, meterH, lora.rfChannel(1), lora.rfThreshold(1));
        } else {
            uint8_t chIdx = lora.activeRfWatchChannel();
            drawRfSparkline(4, y + 37, SCREEN_W - 8, meterH, lora.rfChannel(chIdx), lora.rfThreshold(chIdx));
        }
        listY = y + 37 + meterH + 4;
    }

    if (lora.packetCount() == 0) {
        _spr.setTextDatum(MC_DATUM);
        _spr.setTextColor(COL_MUTED, COL_BG);
        if (isRfWatch) {
            _spr.drawString("Watching live RF bursts...", SCREEN_W / 2, listY + 28, 2);
            _spr.setTextColor(COL_BORDER, COL_BG);
            _spr.drawString("Catches Meshtastic 0x2B & MeshCore Narrow", SCREEN_W / 2, listY + 52);
            _spr.drawString("Press Joystick to Hold on RF Watch", SCREEN_W / 2, listY + 68);
        } else {
            _spr.drawString("Listening for LoRa / Mesh packets...", SCREEN_W / 2, listY + 45, 2);
            _spr.setTextColor(COL_BORDER, COL_BG);
            _spr.drawString("EU868 LoRaWAN + Mesh + RF Burst Watch", SCREEN_W / 2, listY + 72);
            _spr.drawString("Joystick </> picks channel, Press Holds", SCREEN_W / 2, listY + 90);
        }
        _spr.setTextDatum(TL_DATUM);
        return;
    }

    _spr.setTextColor(COL_MUTED, COL_BG);
    _spr.drawString("AGE  PR  TYPE     NODE/ID      RSSI +dB", 6, listY);
    _spr.drawFastHLine(4, listY + 10, SCREEN_W - 8, COL_BORDER);

    int rowY = listY + 14;
    const int rowH = isRfWatch ? 18 : 19;
    const int maxRows = isRfWatch ? 5 : 7;
    uint32_t now = millis();
    uint8_t count = lora.packetCount();
    if (_scroll >= count) _scroll = count > 0 ? count - 1 : 0;

    for (int row = 0; row < maxRows && (_scroll + row) < count; ++row) {
        const LoRaPacket& pkt = lora.packetNewest(static_cast<uint8_t>(_scroll + row));
        uint32_t ageS = (now - pkt.timestampMs) / 1000;
        char ageBuf[16];
        if (ageS < 100) snprintf(ageBuf, sizeof(ageBuf), "%2lus", static_cast<unsigned long>(ageS));
        else snprintf(ageBuf, sizeof(ageBuf), "%2lum", static_cast<unsigned long>(ageS / 60));

        uint16_t rowBg = (row % 2 == 1) ? COL_CARD : COL_BG;
        if (row % 2 == 1) {
            _spr.fillRect(4, rowY - 1, SCREEN_W - 8, rowH - 1, COL_CARD);
        }

        _spr.setTextColor(COL_MUTED, rowBg);
        _spr.drawString(ageBuf, 6, rowY + 1);

        bool isRfPkt = (strcmp(pkt.proto, "RF") == 0);
        uint16_t pcol = (strcmp(pkt.proto, "LW") == 0) ? COL_ACCENT :
                        (strcmp(pkt.proto, "MC") == 0 ? COL_GOOD :
                        (isRfPkt ? COL_WARN : TFT_YELLOW));
        _spr.setTextColor(pcol, rowBg);
        _spr.drawString(pkt.proto, 32, rowY + 1);

        _spr.setTextColor(TFT_WHITE, rowBg);
        char typeCol[9];
        snprintf(typeCol, sizeof(typeCol), "%-8.8s", pkt.pktType);
        _spr.drawString(typeCol, 56, rowY + 1);

        char idCol[13];
        snprintf(idCol, sizeof(idCol), "%-12.12s", pkt.nodeId);
        _spr.drawString(idCol, 110, rowY + 1);

        char sigBuf[16];
        snprintf(sigBuf, sizeof(sigBuf), "%4d %+3d", pkt.rssi, pkt.snr);
        _spr.setTextColor(rssiColor(pkt.rssi), rowBg);
        _spr.drawString(sigBuf, 194, rowY + 1);

        char lenBuf[10];
        if (isRfPkt) {
            if (pkt.len >= 1000) {
                snprintf(lenBuf, sizeof(lenBuf), "%u.%us", pkt.len / 1000, (pkt.len % 1000) / 100);
            } else {
                snprintf(lenBuf, sizeof(lenBuf), "%3ums", pkt.len);
            }
        } else {
            snprintf(lenBuf, sizeof(lenBuf), "%2uB", pkt.len);
        }
        _spr.setTextColor(COL_MUTED, rowBg);
        _spr.setTextDatum(TR_DATUM);
        _spr.drawString(lenBuf, SCREEN_W - 6, rowY + 1);
        _spr.setTextDatum(TL_DATUM);

        rowY += rowH;
    }
}

void AppUI::drawNodesTab(const LoRaScanner& lora) {
    _spr.fillRect(0, BODY_Y, SCREEN_W, BODY_H, COL_BG);

    int y = BODY_Y + 6;
    _spr.setTextSize(1);
    _spr.setTextColor(COL_ACCENT, COL_BG);
    char hdr[48];
    snprintf(hdr, sizeof(hdr), "Discovered Nodes: %u  (Total Pkts: %lu)",
             lora.nodeCount(), static_cast<unsigned long>(lora.totalPackets()));
    _spr.drawString(hdr, 6, y);

    y += 14;
    if (lora.nodeCount() == 0) {
        _spr.setTextDatum(MC_DATUM);
        _spr.setTextColor(COL_MUTED, COL_BG);
        _spr.drawString("No LoRa or Mesh nodes heard yet", SCREEN_W / 2, y + 60, 2);
        _spr.setTextDatum(TL_DATUM);
        return;
    }

    _spr.setTextColor(COL_MUTED, COL_BG);
    _spr.drawString("PR  NODE ID       TYPE    CNT  RSSI  AGE", 6, y);
    _spr.drawFastHLine(4, y + 10, SCREEN_W - 8, COL_BORDER);

    int rowY = y + 14;
    const int rowH = 19;
    const int maxRows = 8;
    uint32_t now = millis();
    uint8_t count = lora.nodeCount();
    if (_scroll >= count) _scroll = count > 0 ? count - 1 : 0;

    for (int row = 0; row < maxRows && (_scroll + row) < count; ++row) {
        const DiscoveredNode& n = lora.node(static_cast<uint8_t>(_scroll + row));
        uint16_t rowBg = (row % 2 == 1) ? COL_CARD : COL_BG;
        if (row % 2 == 1) _spr.fillRect(4, rowY - 1, SCREEN_W - 8, rowH - 1, COL_CARD);

        uint16_t pcol = (strcmp(n.proto, "LW") == 0) ? COL_ACCENT :
                        (strcmp(n.proto, "RF") == 0 ? COL_WARN : COL_GOOD);
        _spr.setTextColor(pcol, rowBg);
        _spr.drawString(n.proto, 6, rowY + 1);

        _spr.setTextColor(TFT_WHITE, rowBg);
        char idBuf[14];
        snprintf(idBuf, sizeof(idBuf), "%-13.13s", n.nodeId);
        _spr.drawString(idBuf, 28, rowY + 1);

        char tBuf[8];
        snprintf(tBuf, sizeof(tBuf), "%-7.7s", n.lastType);
        _spr.setTextColor(COL_MUTED, rowBg);
        _spr.drawString(tBuf, 112, rowY + 1);

        char cBuf[6];
        snprintf(cBuf, sizeof(cBuf), "%3lu", static_cast<unsigned long>(n.count));
        _spr.setTextColor(TFT_WHITE, rowBg);
        _spr.drawString(cBuf, 160, rowY + 1);

        char rBuf[8];
        snprintf(rBuf, sizeof(rBuf), "%4d", n.lastRssi);
        _spr.setTextColor(rssiColor(n.lastRssi), rowBg);
        _spr.drawString(rBuf, 192, rowY + 1);

        uint32_t ageS = (now - n.lastSeenMs) / 1000;
        char aBuf[12];
        if (ageS < 100) snprintf(aBuf, sizeof(aBuf), "%3lus", static_cast<unsigned long>(ageS));
        else snprintf(aBuf, sizeof(aBuf), "%3lum", static_cast<unsigned long>(ageS / 60));
        _spr.setTextColor(COL_MUTED, rowBg);
        _spr.drawString(aBuf, 232, rowY + 1);

        if (n.extra[0]) {
            char eBuf[10];
            snprintf(eBuf, sizeof(eBuf), "%-9.9s", n.extra);
            _spr.setTextColor(TFT_YELLOW, rowBg);
            _spr.drawString(eBuf, 262, rowY + 1);
        }

        rowY += rowH;
    }
}

void AppUI::drawStatusTab(const BatteryMonitor& bat, const LoRaScanner& lora, const GnssMonitor& gnss, const SdLogger& sd) {
    _spr.fillRect(0, BODY_Y, SCREEN_W, BODY_H, COL_BG);
    _spr.setTextSize(1);

    // 1. Battery Card (46px)
    int y = BODY_Y + 3;
    _spr.fillRoundRect(6, y, SCREEN_W - 12, 46, 4, COL_CARD);
    _spr.drawRoundRect(6, y, SCREEN_W - 12, 46, 4, COL_BORDER);
    _spr.setTextColor(COL_ACCENT, COL_CARD);
    _spr.drawString("BATTERY (BQ27441 @ 0x55)", 12, y + 3);

    const BatteryState& bs = bat.state();
    if (!bs.detected) {
        _spr.setTextColor(COL_BAD, COL_CARD);
        _spr.drawString("Not detected on Wire I2C", 12, y + 18);
    } else {
        uint16_t scol = bs.isCharging ? COL_ACCENT : (bs.soc > 30 ? COL_GOOD : COL_WARN);
        char b1[56], b2[56];
        snprintf(b1, sizeof(b1), "%-11s %3u%%  %.3fV  %+dmA  %.1fC",
                 bat.statusText(), bs.soc, bs.voltageMv / 1000.0f, bs.currentMa, bs.tempC);
        if (bs.currentMa < -5) {
            float hrs = static_cast<float>(bs.remainCapMah) / static_cast<float>(-bs.currentMa);
            snprintf(b2, sizeof(b2), "Cap:%u/%umAh ~%.1fh | PWR:%s WiFi:OFF",
                     bs.remainCapMah, bs.fullCapMah, hrs,
                     lora.isEcoMode() ? "ECO" : "NORM");
        } else {
            snprintf(b2, sizeof(b2), "Cap:%u/%umAh %+dmW | PWR:%s WiFi:OFF",
                     bs.remainCapMah, bs.fullCapMah, bs.powerMw,
                     lora.isEcoMode() ? "ECO" : "NORM");
        }
        _spr.setTextColor(scol, COL_CARD);
        _spr.drawString(b1, 12, y + 16);
        _spr.setTextColor(COL_MUTED, COL_CARD);
        _spr.drawString(b2, 12, y + 30);
    }

    // 2. LoRa-E5 Card (56px)
    y += 49;
    _spr.fillRoundRect(6, y, SCREEN_W - 12, 56, 4, COL_CARD);
    _spr.drawRoundRect(6, y, SCREEN_W - 12, 56, 4, COL_BORDER);
    _spr.setTextColor(COL_ACCENT, COL_CARD);
    _spr.drawString("LORA-E5 (Serial1 ROLE=1)", 12, y + 3);

    const LoRaInfo& li = lora.info();
    if (!li.detected) {
        _spr.setTextColor(COL_BAD, COL_CARD);
        _spr.drawString("Not detected on Serial1", 12, y + 18);
    } else {
        char l1[56], l2[56], l3[56];
        snprintf(l1, sizeof(l1), "OK FW:%.10s  %.6s  %.6s  RX:%s",
                 li.version[0] ? li.version : "-",
                 li.tempStr[0] ? li.tempStr : "-",
                 li.vddStr[0] ? li.vddStr : "-",
                 li.rxActive ? "ON" : "OFF");
        snprintf(l2, sizeof(l2), "EUI:%.24s", li.devEui[0] ? li.devEui : "n/a");
        snprintf(l3, sizeof(l3), "MeshRF 869.5:%ddB(pk%d) .618:%d",
                 li.meshEuRssi, li.meshEuPeakRssi, li.meshUkRssi);
        _spr.setTextColor(COL_GOOD, COL_CARD);
        _spr.drawString(l1, 12, y + 15);
        _spr.setTextColor(TFT_WHITE, COL_CARD);
        _spr.drawString(l2, 12, y + 28);
        _spr.setTextColor(COL_MUTED, COL_CARD);
        _spr.drawString(l3, 12, y + 41);
    }

    // 3. GNSS / GPS Card (45px)
    y += 59;
    _spr.fillRoundRect(6, y, SCREEN_W - 12, 45, 4, COL_CARD);
    _spr.drawRoundRect(6, y, SCREEN_W - 12, 45, 4, COL_BORDER);
    _spr.setTextColor(COL_ACCENT, COL_CARD);
    _spr.drawString("GNSS / GPS (D3/D2)", 12, y + 3);

    const GnssState& gs = gnss.state();
    if (gnss.isSleeping()) {
        _spr.setTextColor(COL_MUTED, COL_CARD);
        _spr.drawString("SLEEPING (power save) - Press < to wake", 12, y + 18);
    } else if (!gs.detected) {
        char g1[56];
        snprintf(g1, sizeof(g1), "Not detected (rxBytes:%lu)", static_cast<unsigned long>(gs.bytesRx));
        _spr.setTextColor(COL_WARN, COL_CARD);
        _spr.drawString(g1, 12, y + 17);
    } else {
        char g1[56], g2[56];
        snprintf(g1, sizeof(g1), "OK NMEA:%lu Sats:%u/%u %s UTC:%s",
                 static_cast<unsigned long>(gs.nmeaCount),
                 gs.satsUsed, gs.satsInView,
                 gs.hasFix ? "FIX" : "NOFIX",
                 gs.utcTime[0] ? gs.utcTime : "--:--");
        if (gs.hasFix) {
            snprintf(g2, sizeof(g2), "%.5f, %.5f Alt:%.0fm HDOP:%.1f", gs.lat, gs.lon, gs.altM, gs.hdop);
        } else {
            snprintf(g2, sizeof(g2), "Searching sky (take near window/outdoors)");
        }
        _spr.setTextColor(gs.hasFix ? COL_GOOD : TFT_YELLOW, COL_CARD);
        _spr.drawString(g1, 12, y + 16);
        _spr.setTextColor(COL_MUTED, COL_CARD);
        _spr.drawString(g2, 12, y + 30);
    }

    // 4. microSD Card (36px)
    y += 48;
    _spr.fillRoundRect(6, y, SCREEN_W - 12, 36, 4, COL_CARD);
    _spr.drawRoundRect(6, y, SCREEN_W - 12, 36, 4, COL_BORDER);
    _spr.setTextColor(COL_ACCENT, COL_CARD);
    _spr.drawString("MICROSD LOG", 12, y + 3);

    const SdState& ss = sd.state();
    char s1[56];
    if (ss.mounted) {
        snprintf(s1, sizeof(s1), "%s %luMB %s  Pkt:%lu Evt:%lu",
                 sd.cardTypeStr(), static_cast<unsigned long>(ss.cardSizeMb),
                 ss.logPath, static_cast<unsigned long>(ss.packetsLogged),
                 static_cast<unsigned long>(ss.eventsLogged));
        _spr.setTextColor(COL_GOOD, COL_CARD);
    } else {
        snprintf(s1, sizeof(s1), "%s (Press * to remount)", ss.lastError);
        _spr.setTextColor(COL_WARN, COL_CARD);
    }
    _spr.drawString(s1, 12, y + 18);
}

void AppUI::render(const BatteryMonitor& bat, const LoRaScanner& lora, const GnssMonitor& gnss, const SdLogger& sd, bool forceFull) {
    if (_asleep || !_hasSprite) return;
    uint32_t now = millis();
    uint32_t minIntervalMs = (lora.isRfWatchPreset() && _tab == UiTab::ACTIVITY) ? 180 : 1000;
    if (!forceFull && (now - _lastRenderMs < minIntervalMs)) return;
    _lastRenderMs = now;

    drawHeader(bat, lora);
    switch (_tab) {
        case UiTab::ACTIVITY:
            drawActivityTab(lora);
            break;
        case UiTab::NODES:
            drawNodesTab(lora);
            break;
        case UiTab::STATUS:
            drawStatusTab(bat, lora, gnss, sd);
            break;
    }
    drawFooter(lora, sd);
    _spr.pushSprite(0, 0);
}
