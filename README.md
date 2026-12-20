# ESP32 Smart Speaker

Custom portable Bluetooth smart speaker built around a dual-MCU architecture (**ESP32-WROVER-IE** + **ESP32-C3 SuperMini**) with real-time synchronized lyrics, adaptive 3-band EQ, touchscreen UI, and bass-reactive ambient lighting.

## Architecture

- **Main MCU (`wrover/`) — ESP32-WROVER-IE:** Handles Bluetooth A2DP sink, AVRCP metadata & playback sync, I2S audio pipeline (3-band EQ, dynamic loudness, software SFX), TFT display & touch UI on Core 1, INA219 voltage monitoring, and WS2812B LED animations.
- **Co-processor (`c3-lyrics/`) — ESP32-C3 SuperMini:** Connects to Wi-Fi, fetches synced LRC lyrics from [LRCLIB](https://lrclib.net/) over HTTPS, parses/normalizes UTF-8 timestamps, and streams lines to the WROVER over UART. Supports OTA updates with fallback AP mode.

## Features

- **Bluetooth Audio Pipeline:** A2DP sink with `arduino-audio-tools`, 3-band equalizer, adaptive loudness EQ based on volume level, and Xtreme gain mode (voltage-guarded).
- **Touchscreen UI (ST7789V + XPT2046):**
  - **Lyrics Screen:** Smooth exponential-decay scrolling synced lyrics with UTF-8 word wrapping and header playback timer.
  - **Control Panel:** Marquee track title/artist, play/pause/prev/next controls, volume adjustment, battery voltage, bass EQ readout, and uptime.
  - **Settings:** Persistent NVS toggles (`Preferences`) for brightness, adaptive EQ, auto-reconnect, ambient LEDs, and Xtreme mode.
- **Ambient Lighting:** 6-LED WS2812B strip driven by a decimated two-stage low-pass filter (~120 Hz) isolating bass energy from the PCM stream.
- **UART Lyrics Protocol:** Lightweight line-based link between WROVER and C3 (`T:`, `A:`, `D:`, `LREQ:` / `LSTART:`, `LLINE:`, `LEND:`, `LNONE:`, `LERR:`).

## Hardware & Pinout

### ESP32-WROVER-IE Connections

| Module | Signal | ESP32-WROVER Pin | Notes |
| --- | --- | --- | --- |
| **PCM5102A** (I2S DAC) | BCK | GPIO 25 | Bit clock |
| | LCK (WS) | GPIO 26 | Word select |
| | DATA | GPIO 22 | I2S data out |
| **INA219** (Power monitor) | SDA | GPIO 21 | I2C data |
| | SCL | GPIO 15 | I2C clock |
| **ST7789V** (2.8" TFT) | MOSI | GPIO 13 | HSPI |
| | SCK | GPIO 14 | HSPI |
| | CS | GPIO 5 | Chip select |
| | DC | GPIO 2 | Data / Command |
| | RST | EN / 3.3V | Connected to ESP32 RST or 3.3V |
| | LED | GPIO 32 | PWM backlight |
| **XPT2046** (Touch) | CS | GPIO 33 | Chip select |
| | IRQ | GPIO 35 | Interrupt (input-only) |
| | MOSI | GPIO 23 | VSPI |
| | MISO | GPIO 19 | VSPI |
| | SCK | GPIO 18 | VSPI |
| **WS2812B** (Ambient LEDs) | DATA | GPIO 4 | 6 RGB LEDs |

### Inter-MCU UART Link (115200 8N1)

| ESP32-C3 SuperMini | ESP32-WROVER-IE | Direction |
| --- | --- | --- |
| GPIO 0 (RX) | GPIO 12 (TX) | WROVER → C3 |
| GPIO 1 (TX) | GPIO 34 (RX) | C3 → WROVER |

## Project Structure

```text
esp32-smart-speaker/
├── .gitignore
├── README.md
├── wrover/
│   ├── platformio.ini
│   ├── src/
│   └── include/
└── c3-lyrics/
    ├── platformio.ini
    ├── src/
    └── include/
        └── secrets.example.h