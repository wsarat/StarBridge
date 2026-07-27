# StarBridge

ESP32 Bluetooth-to-WiFi bridge that emulates a Star TSP100IV printer over Bluetooth and forwards ESC/POS data to a real network printer.

## Current Status

- Emulates Star TSP100IV over Bluetooth Classic (SPP)
- Forwards ESC/POS data to a WiFi printer on port 9100
- Supports GrubHub and StarPRINT apps (beginCheckedBlock / endCheckedBlock)
- Web UI for configuration (http://&lt;esp32-ip&gt;)
- Printer identified by MAC address for persistent connection across DHCP changes (manual config for now)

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
- WiFi setup portal (captive portal for first-time config)
- Firmware OTA updates
- Print job logging / debugging

## Build & Flash

```bash
idf.py set-target esp32
idf.py menuconfig    # Set WiFi SSID/password
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

## Web Interface

Once connected to WiFi, open `http://<esp32-ip>/` in a browser:
- Configure printer MAC / cached IP
- Scan the local network for printers
- View current settings

## License

MIT
