#include <Arduino.h>
#include "battery.h"
#include "lora_scanner.h"
#include "gnss.h"
#include "sd_logger.h"
#include "ui.h"

BatteryMonitor gBattery;
LoRaScanner gLoRa;
GnssMonitor gGnss;
SdLogger gSd;
AppUI gUI;

static bool gBuzzerEnabled = true;
static uint32_t gLastBatMs = 0;
static uint32_t gLastSerialReportMs = 0;
static uint32_t gLastBurstLogMs = 0;
static String gCmdBuf;

struct ButtonState {
    uint8_t pin;
    bool lastLevel;
    uint32_t lastChangeMs;
};

static ButtonState gButtons[] = {
    {WIO_KEY_A,    HIGH, 0},
    {WIO_KEY_B,    HIGH, 0},
    {WIO_KEY_C,    HIGH, 0},
    {WIO_5S_UP,    HIGH, 0},
    {WIO_5S_DOWN,  HIGH, 0},
    {WIO_5S_LEFT,  HIGH, 0},
    {WIO_5S_RIGHT, HIGH, 0},
    {WIO_5S_PRESS, HIGH, 0},
};

static bool buttonPressed(uint8_t idx) {
    bool lvl = digitalRead(gButtons[idx].pin);
    uint32_t now = millis();
    if (lvl != gButtons[idx].lastLevel && (now - gButtons[idx].lastChangeMs) > 60) {
        gButtons[idx].lastLevel = lvl;
        gButtons[idx].lastChangeMs = now;
        if (lvl == LOW) return true;
    }
    return false;
}

static void beepShort(uint16_t freqHz = 2200, uint16_t durMs = 30) {
    if (!gBuzzerEnabled) return;
    tone(WIO_BUZZER, freqHz, durMs);
}

static void printFullStatus() {
    Serial.println();
    Serial.println("========================================");
    Serial.println("  Wio Terminal Battery + LoRa/Mesh App  ");
    Serial.println("========================================");
    gBattery.printReport(Serial);
    gLoRa.printReport(Serial);
    gGnss.printReport(Serial);
    gSd.printReport(Serial);
    gLoRa.printNodes(Serial);
    Serial.printf("Power:     RTL8720DN=OFF | LCD=%s (auto-sleep %us) | LoRa=%s | GNSS=%s\r\n",
                  gUI.isAsleep() ? "SLEEP" : "ON",
                  gUI.autoSleepSec(),
                  gLoRa.isEcoMode() ? "ECO" : "NORM",
                  gGnss.isSleeping() ? "SLEEP" : "ON");
    Serial.println("Commands: status | bat | lora | gps [sleep|wake] | sd [list|dump|remount] | log | eco [on|off] | screen [on|off|<sec>] | watch [dual|eu|uk] | rfthresh <dB> | rfreset | nodes | scan | hold | next | prev | clear | mute | at <CMD>");
    Serial.println("========================================");
}

static void handleSerialCommand(String cmd) {
    cmd.trim();
    if (cmd.length() == 0) return;

    if (cmd.equalsIgnoreCase("status") || cmd.equalsIgnoreCase("help")) {
        gBattery.update();
        printFullStatus();
    } else if (cmd.equalsIgnoreCase("bat")) {
        gBattery.update();
        gBattery.printReport(Serial);
    } else if (cmd.equalsIgnoreCase("lora")) {
        gLoRa.printReport(Serial);
    } else if (cmd.equalsIgnoreCase("gps") || cmd.equalsIgnoreCase("gnss")) {
        gGnss.printReport(Serial);
    } else if (cmd.equalsIgnoreCase("gps sleep")) {
        gGnss.setSleep(true);
        Serial.println("GNSS placed in standby sleep.");
    } else if (cmd.equalsIgnoreCase("gps wake")) {
        gGnss.setSleep(false);
        Serial.println("GNSS woken up.");
    } else if (cmd.equalsIgnoreCase("eco on")) {
        gLoRa.setEcoMode(true);
        Serial.println("LoRa Eco duty-cycle mode ON.");
    } else if (cmd.equalsIgnoreCase("eco off")) {
        gLoRa.setEcoMode(false);
        Serial.println("LoRa Eco duty-cycle mode OFF (continuous RX).");
    } else if (cmd.equalsIgnoreCase("screen off")) {
        gUI.sleep();
        Serial.println("Screen sleeping.");
    } else if (cmd.equalsIgnoreCase("screen on")) {
        gUI.wake();
        Serial.println("Screen awake.");
    } else if (cmd.startsWith("screen ") || cmd.startsWith("SCREEN ")) {
        int sec = cmd.substring(7).toInt();
        if (sec < 0) sec = 0;
        gUI.setAutoSleepSec(static_cast<uint16_t>(sec));
        gUI.wake();
        Serial.printf("Screen auto-sleep set to %d s (0=never).\r\n", sec);
    } else if (cmd.equalsIgnoreCase("sd")) {
        gSd.printReport(Serial);
        if (gSd.state().mounted) {
            gGnss.pause();
            gSd.listLogs(Serial);
            gGnss.resume();
        }
    } else if (cmd.equalsIgnoreCase("sd list")) {
        gGnss.pause();
        gSd.listLogs(Serial);
        gGnss.resume();
    } else if (cmd.equalsIgnoreCase("sd dump")) {
        gGnss.pause();
        gSd.dumpCurrentLog(Serial);
        gGnss.resume();
    } else if (cmd.equalsIgnoreCase("sd remount")) {
        gGnss.pause();
        gSd.remount();
        gGnss.resume();
        gSd.printReport(Serial);
    } else if (cmd.equalsIgnoreCase("log")) {
        gBattery.update();
        const LoRaPreset& p = gLoRa.currentPreset();
        gGnss.pause();
        bool ok = gSd.logEvent("SYS", "WAYPOINT", "MANUAL", p.freqMhz, p.sf, p.bw,
                               p.netPublic, gLoRa.info().lastChannelRssi,
                               gGnss.state(), gBattery.state(), "");
        gGnss.resume();
        Serial.println(ok ? "Waypoint logged to microSD." : "Waypoint log failed (no microSD mounted).");
    } else if (cmd.equalsIgnoreCase("watch") || cmd.startsWith("watch ") || cmd.startsWith("WATCH ")) {
        String arg = (cmd.length() > 6) ? cmd.substring(6) : "dual";
        arg.trim();
        if (gLoRa.selectRfWatch(arg.c_str())) {
            Serial.printf("Locked RF Burst Watch on [%u] %s (margin +%udB above floor).\r\n",
                          gLoRa.currentPresetIndex(), gLoRa.currentPreset().shortName,
                          static_cast<unsigned>(gLoRa.rfMarginDb()));
        } else {
            Serial.println("Failed to select RF Watch preset.");
        }
    } else if (cmd.startsWith("rfthresh ") || cmd.startsWith("RFTHRESH ")) {
        int db = cmd.substring(9).toInt();
        if (db < 4) db = 4;
        if (db > 30) db = 30;
        gLoRa.setRfMarginDb(static_cast<uint8_t>(db));
        Serial.printf("RF burst margin set to +%udB above noise floor (.525 th=%d, .618 th=%d).\r\n",
                      static_cast<unsigned>(gLoRa.rfMarginDb()),
                      static_cast<int>(gLoRa.rfThreshold(0)),
                      static_cast<int>(gLoRa.rfThreshold(1)));
    } else if (cmd.equalsIgnoreCase("rfreset")) {
        gLoRa.resetRfStats();
        Serial.println("Reset RF Watch floor, peak & burst stats.");
    } else if (cmd.equalsIgnoreCase("nodes")) {
        gLoRa.printNodes(Serial);
    } else if (cmd.equalsIgnoreCase("scan")) {
        gLoRa.setAutoScan(true);
        Serial.println("Auto-scan enabled.");
    } else if (cmd.equalsIgnoreCase("hold")) {
        gLoRa.setAutoScan(false);
        Serial.printf("Holding on preset [%u] %s\r\n",
                      gLoRa.currentPresetIndex(), gLoRa.currentPreset().shortName);
    } else if (cmd.equalsIgnoreCase("next")) {
        gLoRa.nextPreset();
        Serial.printf("Switched to [%u] %s\r\n",
                      gLoRa.currentPresetIndex(), gLoRa.currentPreset().shortName);
    } else if (cmd.equalsIgnoreCase("prev")) {
        gLoRa.prevPreset();
        Serial.printf("Switched to [%u] %s\r\n",
                      gLoRa.currentPresetIndex(), gLoRa.currentPreset().shortName);
    } else if (cmd.equalsIgnoreCase("clear")) {
        gLoRa.clearHistory();
        Serial.println("Cleared packet & node history.");
    } else if (cmd.equalsIgnoreCase("mute")) {
        gBuzzerEnabled = !gBuzzerEnabled;
        Serial.printf("Buzzer: %s\r\n", gBuzzerEnabled ? "ON" : "MUTED");
    } else if (cmd.startsWith("at ") || cmd.startsWith("AT ")) {
        String atCmd = cmd.substring(3);
        atCmd.trim();
        gGnss.pause();
        gLoRa.sendRawAT(atCmd.c_str(), Serial);
        gGnss.resume();
    } else if (cmd.startsWith("preset ") || cmd.startsWith("PRESET ")) {
        int idx = cmd.substring(7).toInt();
        if (idx < 0 || idx >= gLoRa.presetCount()) {
            Serial.printf("Invalid preset index %d (valid: 0..%u)\r\n",
                          idx, static_cast<unsigned>(gLoRa.presetCount() - 1));
        } else if (!gLoRa.isPresetSupported(static_cast<uint8_t>(idx))) {
            Serial.printf("Preset [%d] %s is not supported by this LoRa-E5 firmware.\r\n",
                          idx, gLoRa.preset(static_cast<uint8_t>(idx)).shortName);
        } else {
            gLoRa.setAutoScan(false);
            gLoRa.selectPreset(static_cast<uint8_t>(idx));
            Serial.printf("Locked to preset [%u] %s\r\n",
                          gLoRa.currentPresetIndex(), gLoRa.currentPreset().shortName);
        }
    } else {
        Serial.printf("Unknown command: %s (try 'status')\r\n", cmd.c_str());
    }
    gUI.render(gBattery, gLoRa, gGnss, gSd, true);
}

void setup() {
    // Immediately power down unused RTL8720DN Wi-Fi/BLE coprocessor (~60-75 mA saved!)
    pinMode(RTL8720D_CHIP_PU, OUTPUT);
    digitalWrite(RTL8720D_CHIP_PU, LOW);
    pinMode(RTL8720D_GPIO0, INPUT);
    pinMode(RTL8720D_MISO_PIN, INPUT);
    pinMode(RTL8720D_MOSI_PIN, INPUT);
    pinMode(RTL8720D_SCK_PIN, INPUT);
    pinMode(RTL8720D_SS_PIN, INPUT);

    Serial.begin(115200);
    pinMode(WIO_BUZZER, OUTPUT);
    for (auto& b : gButtons) {
        pinMode(b.pin, INPUT_PULLUP);
    }

    gUI.begin();
    gUI.showSplash("Probing Battery (I2C)...", "Please wait");

    gBattery.begin();

    gUI.showSplash("Probing microSD (SPI2)...", "Mounting FAT filesystem");
    gSd.begin();

    gUI.showSplash("Probing LoRa-E5 (Serial1)...", "Running AT self-test");
    gLoRa.setAtHooks([]() { gGnss.pause(); }, []() { gGnss.resume(); });
    gLoRa.begin(&Serial);

    gUI.showSplash("Probing GNSS/GPS (D3/D2)...", "Listening for NMEA");
    gGnss.begin();

    // Wait briefly for USB Serial so host catches startup report, without blocking standalone battery use
    uint32_t t0 = millis();
    while (!Serial && (millis() - t0) < 1500) {
        delay(10);
    }
    printFullStatus();

    // Start on Activity tab (or Status tab if LoRa wasn't detected so diagnostics are visible immediately)
    gUI.setTab(gLoRa.info().detected ? UiTab::ACTIVITY : UiTab::STATUS);
    gUI.render(gBattery, gLoRa, gGnss, gSd, true);

    gLastBatMs = millis();
    gLastSerialReportMs = millis();
}

void loop() {
    gGnss.loop();
    gLoRa.loop();

    uint8_t newPkts = gLoRa.consumeNewPacketCount();
    if (newPkts > 0) {
        bool isRf = (gLoRa.packetCount() > 0 && strcmp(gLoRa.packetNewest(0).proto, "RF") == 0);
        beepShort(isRf ? 2900 : 2400, isRf ? 45 : 35);
        if (gSd.state().mounted && gLoRa.packetCount() > 0) {
            uint8_t toLog = newPkts;
            if (toLog > gLoRa.packetCount()) toLog = gLoRa.packetCount();
            gGnss.pause();
            // Log oldest-to-newest so CSV timestamps remain strictly monotonic
            for (int i = static_cast<int>(toLog) - 1; i >= 0; --i) {
                const LoRaPacket& pkt = gLoRa.packetNewest(static_cast<uint8_t>(i));
                const LoRaPreset& preset = gLoRa.preset(pkt.presetIdx);
                gSd.logPacket(pkt, preset, gGnss.state(), gBattery.state());
            }
            gGnss.resume();
        }
        gUI.render(gBattery, gLoRa, gGnss, gSd, true);
    }

    // Legacy fallback RF burst check on non-RF_WATCH presets (RF_WATCH logs bursts directly via consumePacketFlag)
    if (gSd.state().mounted && gLoRa.info().detected && !gLoRa.isRfWatchPreset() && (millis() - gLastBurstLogMs) > 5000) {
        const LoRaInfo& li = gLoRa.info();
        if (li.meshEuRssi >= -98 || li.meshUkRssi >= -98) {
            gLastBurstLogMs = millis();
            bool isUk = (li.meshUkRssi >= li.meshEuRssi);
            gGnss.pause();
            gSd.logEvent("RF", "RF_BURST", isUk ? "MESH_869618" : "MESH_869525",
                         isUk ? "869.618" : "869.525", "RSSI", isUk ? "62.5" : "250", false,
                         isUk ? li.meshUkRssi : li.meshEuRssi,
                         gGnss.state(), gBattery.state(), "");
            gGnss.resume();
        }
    }

    // Handle buttons — first press when screen is asleep wakes it cleanly without triggering actions
    bool anyPress = false;
    bool pressed[8] = {false};
    for (uint8_t i = 0; i < 8; ++i) {
        pressed[i] = buttonPressed(i);
        if (pressed[i]) anyPress = true;
    }

    bool uiDirty = gLoRa.consumeStateChanged();
    if (anyPress) {
        if (gUI.isAsleep()) {
            gUI.wake();
            gBattery.update();
            uiDirty = true;
            // Consume this wake press so it doesn't accidentally change mode/channel
            for (uint8_t i = 0; i < 8; ++i) pressed[i] = false;
        } else {
            gUI.touchActivity();
        }
    }

    if (pressed[0]) { // KEY_A
        gUI.setTab(UiTab::ACTIVITY);
        uiDirty = true;
    }
    if (pressed[1]) { // KEY_B
        gUI.setTab(UiTab::NODES);
        uiDirty = true;
    }
    if (pressed[2]) { // KEY_C
        gUI.setTab(UiTab::STATUS);
        uiDirty = true;
    }
    if (pressed[3]) { // 5S_UP
        if (gUI.tab() == UiTab::STATUS) {
            gUI.sleep();
        } else {
            gUI.scrollUp();
            uiDirty = true;
        }
    }
    if (pressed[4]) { // 5S_DOWN
        uint8_t maxItems = (gUI.tab() == UiTab::NODES) ? gLoRa.nodeCount() : gLoRa.packetCount();
        gUI.scrollDown(maxItems);
        uiDirty = true;
    }
    if (pressed[5]) { // 5S_LEFT
        if (gUI.tab() == UiTab::STATUS) {
            gGnss.setSleep(!gGnss.isSleeping());
            beepShort(gGnss.isSleeping() ? 1000 : 2000, 25);
        } else {
            gLoRa.prevPreset();
        }
        uiDirty = true;
    }
    if (pressed[6]) { // 5S_RIGHT
        if (gUI.tab() == UiTab::STATUS) {
            gLoRa.setEcoMode(!gLoRa.isEcoMode());
            beepShort(gLoRa.isEcoMode() ? 1400 : 2200, 25);
        } else {
            gLoRa.nextPreset();
        }
        uiDirty = true;
    }
    if (pressed[7]) { // 5S_PRESS
        if (gUI.tab() == UiTab::STATUS) {
            gGnss.pause();
            if (!gSd.state().mounted) {
                bool ok = gSd.remount();
                beepShort(ok ? 2200 : 800, 35);
            } else {
                const LoRaPreset& p = gLoRa.currentPreset();
                bool ok = gSd.logEvent("SYS", "WAYPOINT", "BUTTON", p.freqMhz, p.sf, p.bw,
                                       p.netPublic, gLoRa.info().lastChannelRssi,
                                       gGnss.state(), gBattery.state(), "");
                beepShort(ok ? 2600 : 800, 35);
            }
            gGnss.resume();
        } else {
            gLoRa.setAutoScan(!gLoRa.isAutoScan());
            beepShort(gLoRa.isAutoScan() ? 1800 : 1200, 25);
        }
        uiDirty = true;
    }

    // Serial command input
    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            handleSerialCommand(gCmdBuf);
            gCmdBuf = "";
        } else if (gCmdBuf.length() < 96) {
            gCmdBuf += c;
        }
    }

    uint32_t now = millis();
    if (now - gLastBatMs >= 3000) {
        gLastBatMs = now;
        gBattery.update();
        if (!gUI.isAsleep()) uiDirty = true;
    }

    gUI.checkAutoSleep();

    // Periodic concise serial telemetry every 10s so late serial connections see live state immediately
    if (now - gLastSerialReportMs >= 10000) {
        gLastSerialReportMs = now;
        if (Serial) {
            const BatteryState& bs = gBattery.state();
            const GnssState& gs = gGnss.state();
            Serial.printf("[HEARTBEAT] BAT=%s %u%% %umV %+dmA | LCD=%s | LORA=%s %s PKTS=%lu N=%u | GNSS=%s %s sats=%u/%u\r\n",
                          gBattery.statusText(), bs.soc, bs.voltageMv, bs.currentMa,
                          gUI.isAsleep() ? "SLP" : "ON",
                          gLoRa.info().detected ? (gLoRa.isRadioSleeping() ? "SLP" : "OK") : "NONE",
                          gLoRa.currentPreset().shortName,
                          static_cast<unsigned long>(gLoRa.totalPackets()),
                          gLoRa.nodeCount(),
                          gGnss.isSleeping() ? "SLP" : (gs.detected ? "OK" : "NONE"),
                          gs.hasFix ? "FIX" : "NOFIX",
                          gs.satsUsed, gs.satsInView);
        }
    }

    gUI.render(gBattery, gLoRa, gGnss, gSd, uiDirty);

    // Put SAMD51 CPU into light IDLE sleep until next interrupt (SysTick 1ms / Serial / EXTINT)
    if (!Serial.available() && !Serial1.available()) {
        __WFI();
    }
}
