# ESP32 CSI Motion Radar

Real-time room motion sensing using **WiFi Channel State Information (CSI)** on an ESP32 board, with live **2D heatmap** and **3D hologram** visualizations on a laptop.

No camera, no wearables, no extra sensors required.

## Architecture

```
Laptop ──UDP pings (100/s, port 5000)──► 2.4 GHz Router ──WiFi──► ESP32
                                                                   │ CSI callback (64 LLTF subcarriers)
Laptop ◄────────── RSSI + amplitude frames (UDP, port 5001) ───────┘
  │
  ├─ Normalize each frame (cancels router auto-gain jumps)
  ├─ Compute motion score = mean per-subcarrier std over 1 s window
  ├─ 10 s still-room calibration → robust MAD threshold
  └─ Live 2D matplotlib heatmap (wifi_radar_2d.py) or 3D Three.js view (wifi_radar_3d.py)
```

## Hardware

- **ESP32** board (tested on `ESP32-D0WDQ6-V3`, revision v3.1)
  - Also supports ESP32-C3 (auto-applies `WIFI_POWER_8_5dBm` workaround) and ESP32-S3
- **2.4 GHz WiFi router** (ESP32 does not support 5 GHz)
- **Laptop** connected to the **same router/subnet** as the ESP32
- **USB data cable** for flashing and power

## What It Can & Can't Do

- **Can:** Detect motion vs. still room, sense disturbances through walls (signal permitting), stream live subcarrier data.
- **Can't (single board):** True skeleton/pose tracking, counting multiple people, or identifying individuals. The 3D figure is a motion-driven visualization; the floor tiles reflect real subcarrier disturbances.

## Setup

### 1. Configure & Flash Firmware

Copy the credentials template and fill in your **exact** (case-sensitive) 2.4 GHz WiFi SSID and password:

```bash
cp firmware/esp32_csi_radar/secrets.h.example firmware/esp32_csi_radar/secrets.h
```

`secrets.h` is gitignored so your credentials are never committed.

Compile and flash with `arduino-cli` (example for classic ESP32 on `/dev/ttyUSB0`):

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/esp32_csi_radar
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 firmware/esp32_csi_radar
```

Open Serial Monitor at `115200` baud to confirm the board connects and note its `ESP32_IP`.

### 2. Run Laptop Visualizer

Make sure your laptop is on the **same WiFi network** as the ESP32, then install dependencies:

```bash
pip3 install -r laptop/requirements.txt
```

Run the **3D hologram view** (opens `http://localhost:8000`):

```bash
python3 laptop/wifi_radar_3d.py <ESP32_IP>
```

Or run the **2D live heatmap**:

```bash
python3 laptop/wifi_radar_2d.py <ESP32_IP>
```

Keep the room still for the **first 10 seconds** while it calibrates. In the 3D view, drag to orbit, scroll to zoom, press `R` to toggle auto-rotate, and press `C` to recalibrate.

## Project Structure

- `firmware/esp32_csi_radar/esp32_csi_radar.ino` — ESP32 WiFi + CSI capture & UDP streamer (with disconnect reason logging and 5 s health stats)
- `firmware/esp32_csi_radar/secrets.h.example` — WiFi credentials template
- `laptop/csi_radar_core.py` — Shared UDP client, subcarrier normalization, and robust MAD threshold calibration
- `laptop/wifi_radar_2d.py` — Matplotlib live subcarrier heatmap & motion score chart
- `laptop/wifi_radar_3d.py` — Local HTTP/SSE server for the 3D hologram
- `laptop/radar3d.html` — Three.js 3D visualization frontend

## Credits

- Inspired by and analyzed from [Sudhakaran7/esp32-wifi-radar](https://github.com/Sudhakaran7/esp32-wifi-radar)
- Built with [Espressif ESP-IDF WiFi CSI API](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi-driver/wifi-vendor-features.html)

## License

Apache License 2.0 — see [LICENSE](LICENSE).
