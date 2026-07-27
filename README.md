# StarBridge

ESP32 Bluetooth-to-WiFi bridge that emulates a Star TSP100IV printer over Bluetooth and forwards ESC/POS data to a real network printer.

## Current Status

- Emulates Star TSP100IV over Bluetooth Classic (SPP)
- Forwards ESC/POS data to a WiFi printer on port 9100
- Supports GrubHub and StarPRINT apps (beginCheckedBlock / endCheckedBlock)
- Web UI for configuration (http://&lt;esp32-ip&gt;)
- Printer auto-discovery via network scan (ARP + raw TCP connect on port 9100)
- Printer identified by MAC address for persistent connection across DHCP changes
- Setup AP mode: press button G39 at boot (or leave no SSID configured) to enter AP mode at `192.168.4.1` for first-time WiFi configuration
- Factory reset button in web UI (Bridge Info card)

## Roadmap

### Phase 1 — Generic Receipt Printer Support
Make the bridge work with any common WiFi receipt printer (e.g. Chinese thermal printers on port 9100):
- Translate Star-specific ESC/POS commands to generic ESC/POS
- Map Star status polling (ASB) to commands understood by common printers
- Support for printers like: XPRINTER, Koolertron, MUNBYN, Star TSP143 (already works), etc.

### Phase 2 — Native Star TSP Emulation (port 9100)
Add the ability to run a TCP server on port 9100 so the ESP32 itself acts as a Star TSP100IV WiFi printer:
- Accept raw TCP connections on port 9100
- Respond with valid Star ASB status packets
- Forward print data to Bluetooth-connected devices or directly to a receipt printer
- This would allow apps that only support WiFi Star printers to work without a real Star printer

### Phase 3 — Web Config Improvements
- Firmware OTA updates
- Print job logging / debugging

## Hardware

- **ESP32-DevKitC** or similar ESP32 board
- **Button G39** (optional) — connect a momentary push button between GPIO 39 and GND to force AP setup mode at boot. Input-only GPIOs 34-39 need an external pull-up resistor (e.g. 10kΩ to 3.3V) if used.

## Build & Flash

```bash
idf.py set-target esp32
idf.py menuconfig    # Configure setup button GPIO, AP SSID/channel (optional)
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

WiFi credentials and printer settings are configured through the web UI — no need to set them in menuconfig.

## Web Interface

If WiFi is already configured, open `http://<esp32-ip>/` in a browser.

If no SSID is saved (first boot) or the setup button is held at boot, the ESP32 starts an open AP with SSID `StarBridge-Setup` (configurable) at `192.168.4.1`. Connect to it and navigate to `http://192.168.4.1/` to configure WiFi credentials.

### Pages / Actions

- **Settings** — Configure printer MAC/IP/port and WiFi SSID/password
- **Scan Network** — Scan the LAN for printers on port 9100; click a row to auto-fill printer fields
- **Reset Settings** — Erase all saved settings (WiFi, printer) and reboot

## License

MIT
