# Wio Terminal LoRa, Mesh & GNSS Wardriving Scanner

A flicker-free, low-power PlatformIO firmware for the **Seeed Wio Terminal** stacked with the **Battery Chassis** and **LoRa-E5 + GNSS Chassis** to discover LoRaWAN and Mesh RF activity, track battery & GPS state, and log geotagged CSV coverage data to a microSD card.

## Hardware Supported
- **Seeed Wio Terminal** (`SAMD51P19A`, 320×240 ILI9341 TFT LCD, 5-way joystick, 3 top buttons, buzzer)
- **Wio Terminal Battery Chassis (650 mAh)** — TI `BQ27441-G1A` fuel gauge on I2C `Wire` (`0x55`)
- **Wio Terminal LoRaWAN Chassis**
  - **LoRa-E5 (STM32WLE5JC)** on `Serial1` @ `9600` baud in **Slave mode (`-DROLE=1`)**
  - **Quectel GNSS / GPS** on `D3`/`D2` (`BCM24`/`BCM23`) SoftSerial @ `9600` baud
- **microSD Card** (FAT32) on `SPI2`

## Key Features
- **EU868 LoRa & Mesh Discovery (`AT+MODE=TEST` / `RXLRPKT` + `RSSI`):**
  - Auto-scans EU868 **LoRaWAN** channels (`868.1 / 868.3 / 868.5 MHz`, `SF7 / SF9 / SF12`, `BW125`, sync `0x34`), decoding MHDR packet types (`JoinReq`, `UnconfUp`, `ConfUp`, etc.), `DevAddr`, and `FCnt`.
  - Scans **Mesh / Private LoRa** (`869.525 MHz` `SF11 / SF10 / SF7` `BW250` & `868.0 MHz` P2P, sync `0x12`), with MeshCore packet header & `ADVERT` node ID decoding.
  - **Fast RF Burst / Energy Watcher (`RF 869.525`, `RF 869.618`, `RF MESH DUAL`):** Continuously polls `AT+TEST=RSSI` (~12–15 Hz) with an adaptive noise floor, live sparkline meter, burst duration/peak detection, buzzer alert, and CSV logging — reliably detecting **Meshtastic EU_868** (sync word `0x2B`) and **MeshCore UK/EU Narrow** (`BW 62.5 kHz`) transmissions that stock LoRa-E5 AT firmware cannot demodulate directly. Tip: press **Joystick Left once** from startup (or run `watch` over serial) to jump straight to `RF MESH DUAL`, then press Joystick to Hold `[H]`.
  - Deduplicates discovered nodes with hit count, last/best RSSI, SNR, and age.
- **Flicker-Free Double-Buffered UI:** Full-screen 8-bit `TFT_eSprite` framebuffer (`76.8 KB` RAM) for tear-free updates.
- **microSD CSV Wardriving Logger:** Auto-creates `/lora_001.csv`, `/lora_002.csv`, … on FAT32 microSD and flushes every packet, RF burst, or manual waypoint immediately with GPS fix, lat/lon/alt/sats/HDOP, RF params, RSSI/SNR, battery, and raw hex payload.
- **Power Management:**
  - Powers down the unused **RTL8720DN** Wi-Fi/BLE coprocessor (`RTL8720D_CHIP_PU = LOW`).
  - **20s LCD auto-sleep** (backlight OFF + ILI9341 `DISPOFF`/`SLPIN`); any button wakes cleanly without triggering an unintended action.
  - SAMD51 **`__WFI()`** CPU idle sleep between interrupts.
  - Toggleable **GNSS Standby** and **LoRa Eco duty-cycle (`AT+LOWPOWER`)** modes from the `SYS` tab or serial console.

## Controls

### On-Device Buttons & 5-Way Joystick
| Control | Action |
| :--- | :--- |
| **Top Button A** | `FEED` — Live packet feed, active channel & dwell progress |
| **Top Button B** | `NODES` — Deduplicated table of discovered LoRa/Mesh nodes |
| **Top Button C** | `SYS` — Battery, LoRa-E5, GNSS & microSD diagnostics |
| **Joystick Left / Right** (`FEED`/`NODES`) | Step through channel presets manually |
| **Joystick Press** (`FEED`/`NODES`) | Toggle **Auto-Scan `[A]`** vs **Hold/Lock `[H]`** |
| **Joystick Up / Down** (`FEED`/`NODES`) | Scroll packet / node list |
| **Joystick Up** (`SYS`) | Sleep screen immediately |
| **Joystick Left** (`SYS`) | Toggle GNSS sleep / wake |
| **Joystick Right** (`SYS`) | Toggle LoRa `NORM` (continuous RX) vs `ECO` (duty-cycled) |
| **Joystick Press** (`SYS`) | Log a manual GPS + RF waypoint (or remount microSD if empty) |

### USB Serial Console (`115200` baud)
`status` | `bat` | `lora` | `gps [sleep|wake]` | `sd [list|dump|remount]` | `log` | `eco [on|off]` | `screen [on|off|<sec>]` | `watch [dual|eu|uk]` | `rfthresh <dB>` | `rfreset` | `preset <n>` | `nodes` | `scan` | `hold` | `next` | `prev` | `clear` | `mute` | `at <CMD>`

- **`watch [dual|eu|uk]`** — Lock immediately onto `RF MESH DUAL` (`869.525` + `869.618 MHz`), `RF 869.525` (`eu` / `869.525`), or `RF 869.618` (`uk` / `869.618`) in Hold `[H]` mode.
- **`rfthresh <dB>`** — Set the RF burst detection margin above the adaptive noise floor (default `8` dB, range `4–30` dB).
- **`rfreset`** — Reset RF Watch noise-floor baselines, peak RSSI, and burst counters.

## Fast RF Burst / Energy Watcher (Meshtastic & MeshCore Narrow)

### Why it exists
The LoRa-E5's stock Seeed AT firmware (`AT+TEST=RFCFG`) only supports sync words `0x34` (`NET=ON`, LoRaWAN) and `0x12` (`NET=OFF`, Private), bandwidths `125 / 250 / 500 kHz`, and fixed `CR 4/5`. As a result, it cannot directly demodulate packets from devices like the **Seeed SenseCAP Card Tracker T1000-E** running:
- **Meshtastic `EU_868` (`LongFast`):** `869.525 MHz`, `SF11`, `BW250`, **sync word `0x2B`**
- **MeshCore `EU/UK (Narrow)`:** `869.618 MHz`, `SF8`, **`BW 62.5 kHz`**, **`CR 4/8`**

*(Devices running **MeshCore `EU/UK (Wide)`** on `869.525 MHz` `SF11/BW250` sync `0x12` are still decoded directly on the `MESH 869.5 SF11` preset.)*

### How it works
Three `RF_WATCH` presets continuously poll `AT+TEST=RSSI` at ~12–15 Hz instead of waiting for packet demodulation:
| Preset | Frequency | Filter BW | Targets |
| :--- | :--- | :--- | :--- |
| **`RF 869.525`** | `869.525 MHz` | `250 kHz` | Meshtastic `EU_868` (`0x2B`) & MeshCore Wide |
| **`RF 869.618`** | `869.618 MHz` | `125 kHz` | MeshCore `EU/UK (Narrow)` (`BW 62.5 kHz`) |
| **`RF MESH DUAL`** | `869.525` + `869.618 MHz` | `125 kHz` | Alternates rapidly between both channels (~6–7 Hz each) |

- **Adaptive noise floor & burst grouping:** Quiet samples gently track each channel's ambient noise floor (EMA). Readings exceeding `floor + margin` (default `+8 dB`, clamped to `-105..-90 dBm`) open a burst, track peak RSSI and hit count, and emit a single consolidated `RF BURST` event once the signal returns to baseline (or at 4s chunks for continuous transmissions). Auto-scan holds off switching channels while a burst is in progress.
- **Live sparkline UI:** On the `FEED` tab, `RF_WATCH` presets refresh at ~5 Hz and display a scrolling RSSI bar graph (side-by-side in `RF MESH DUAL`) with a dotted threshold line, live floor/peak readouts, and a green `BURST!` highlight.
- **Alerts & quick access:** Detected bursts emit a higher-pitched buzzer chirp (`2900 Hz`), appear in `FEED` and `NODES` as `RF:869.525` / `RF:869.618`, and log immediately to the microSD CSV. From startup preset `[0]`, press **Joystick Left once** to jump straight to `RF MESH DUAL`, then **Joystick Press** to Hold `[H]` (or send `watch` over USB serial).

## CSV Log Schema
```csv
uptime_ms,utc_date,utc_time,gps_fix,lat,lon,alt_m,sats,hdop,preset,freq_mhz,sf,bw,sync,proto,pkt_type,node_id,rssi_dbm,snr_db,len_bytes,bat_pct,bat_mv,hex_payload
```
> For `RF` burst rows, `freq_mhz` records the detected channel (`869.525` or `869.618`), `sync` is `RF`, `proto`/`pkt_type` are `RF`/`BURST`, `node_id` is `RF:869.525` or `RF:869.618`, `snr_db` stores dB above the noise floor, `len_bytes` stores burst duration in ms, and `hex_payload` stores `dur=<ms> flr=<dBm> hits=<count>`.

## Build & Flash (PlatformIO)
```bash
pio run
pio run -t upload
pio device monitor -b 115200
```

> **Note on `ROLE=1` and `lib/Wire`:** The Wio Terminal LoRa-E5 Chassis requires Slave UART mapping (`-DROLE=1`, moving `Serial1` to `SERCOM4`). In `framework-arduino-samd-seeed`, `Wire1` also defines `SERCOM4_*_Handler` unconditionally, causing a linker conflict when using `Wire` (for the Battery Chassis `BQ27441`). The project-local [lib/Wire](lib/Wire) guards `Wire1` behind `#if WIRE_INTERFACES_COUNT > 1 && (!defined(ROLE) || !ROLE)` so `Wire` (`SERCOM3`) and `Serial1` (`SERCOM4`) coexist cleanly without modifying global PlatformIO packages.

## License

This firmware (`src/`, `platformio.ini`, `README.md`) is released under the **[MIT License](LICENSE)**.

The project-local [lib/Wire](lib/Wire) patch is derived from Arduino's SAMD `Wire` library (Copyright © 2015 Arduino LLC) and remains licensed under the **GNU Lesser General Public License v2.1 (or later)**, as stated in its source file headers.
