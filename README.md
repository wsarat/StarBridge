# StarBridge

ESP32 Bluetooth-to-WiFi bridge that emulates a Star TSP100IV printer over Bluetooth and forwards ESC/POS data to a real network printer.

## Current Status

- Emulates Star TSP100IV over Bluetooth Classic (SPP)
- Forwards ESC/POS data to a WiFi printer on port 9100
- Second printer (optional): a copy of every receipt on another Star or Epson/ESC/POS printer
- Generic mode: translates Star print data (raster graphics, cuts, status) for ESC/POS printers such as Epson TM-m30III — tested with a DoorDash tablet
- Supports GrubHub and StarPRINT apps (beginCheckedBlock / endCheckedBlock)
- Web UI for configuration (http://&lt;esp32-ip&gt;)
- Printer auto-discovery via network scan (ARP + raw TCP connect on port 9100)
- Printer identified by MAC address for persistent connection across DHCP changes
- Setup AP mode: press button G39 at boot (or leave no SSID configured) to enter AP mode at `192.168.4.1` for first-time WiFi configuration
- Factory reset button in web UI (Bridge Info card)

## Second printer (copy of every receipt)

The tablet prints to the **main printer**; its status is what the tablet sees. Under **Printers → Second printer** you can add another network printer that gets a copy of every receipt, e.g. a Star at the counter and an Epson in the kitchen. Each printer can be either type:

- **Star**: gets the tablet's bytes unchanged.
- **Epson / ESC/POS**: gets them converted (same converter as generic mode, as a separate instance).

The copy runs in its own task (`mirror_printer.c`) with its own connection and an 8 KB queue, so a slow or switched-off second printer never delays the tablet or the main printer. While the tablet is connected the connection stays open (Epson printers take seconds to accept a new one), and it closes 15 s after the tablet goes quiet so other devices can use the printer. If the second printer can't be reached or can't keep up, its copy is dropped and counted as failed. The tablet is not told about problems with the second printer; the Status card shows them (last copy, copied / failed counts, last error). A second printer found by scanning is remembered by MAC and found again if its IP changes.

## Workarounds

### Bluetooth Class of Device is overwritten by SPP init (Android printer recognition)

**Symptom:** The bridge pairs fine over Bluetooth, but Android (e.g. a DoorDash tablet) does not list it as a *printer* during a Bluetooth scan — it shows up as a generic/unclassified device instead.

**Cause:** To be listed as a Bluetooth printer, the device must advertise Class of Device (CoD) `0x040680` (Imaging major + Printer minor = Android's `BluetoothClass.Device.PRINTER`, `0x0680`, plus the Rendering service bit). The problem is a known ESP-IDF issue ([espressif/esp-idf#13286](https://github.com/espressif/esp-idf/issues/13286), [#10113](https://github.com/espressif/esp-idf/issues/10113)): calling `esp_spp_init()` / `esp_spp_enhanced_init()` runs `bta_jv_enable()` internally, which **overwrites the major/minor CoD back to `0x1F00` (unclassified)**. So setting the CoD once during Bluetooth init — before SPP is started — gets silently reverted, and Android receives `0x1F00` in the inquiry response.

**Workaround (in `main/bt_spp_server.c`):** Re-apply the printer CoD *after* the SPP stack finishes initializing, not just at init time:

- Call `set_printer_cod()` again in the `ESP_SPP_INIT_EVT` callback (right after `bta_jv_enable()` has run).
- Call it again in the `ESP_SPP_START_EVT` callback (bta_av registration can clobber it too), then re-announce discoverability with `esp_bt_gap_set_scan_mode()`.

With this, `esp_bt_gap_get_cod()` reads back `service=32 major=6 minor=0x20` and Android lists the device as a Bluetooth printer.

Related requirements for Android to recognize it as a Star printer:

- Star Micronics MAC OUI `00:11:62` (set via `esp_base_mac_addr_set()` at boot) — the StarPRNT SDK used by e.g. DoorDash only accepts these OUIs.
- Device name matching `TSP100IV-XXXXX`.

## Roadmap

### Phase 1 — Generic Receipt Printer Support
Make the bridge work with any common WiFi receipt printer (e.g. Chinese thermal printers on port 9100):
- Translate Star-specific ESC/POS commands to generic ESC/POS
- Map Star status polling (ASB) to commands understood by common printers
- Support for printers like: XPRINTER, Koolertron, MUNBYN, Epson TM-T30III / TM-T20 / TM-T88, Star TSP143 (already works), etc.

Star print data is translated in generic mode: Star raster graphics (`ESC * r A` … `b n1 n2` lines … `ESC * r B`, as sent to raster-only TSP100 printers) and StarPRNT `ESC GS S` images become ESC/POS `GS v 0` images (clipped to 576 dots / 80 mm); Star cuts (`ESC d n`, `ESC FF EOT`, end of raster job) become `GS V` feed-and-cut. Status queries use `DLE EOT 1`.

In generic mode the bridge keeps one connection to the printer open while the tablet polls status (about once a second) and closes it 3 s after polling stops. Epson TM printers take one to several seconds to accept each new connection, so querying over a fresh connection per poll timed out and the tablet showed the printer as offline. If a reply is late, the last real status is repeated for up to 10 s instead of reporting offline.

**Epson (e.g. TM-m30III) setup:**
1. In the web UI choose **Generic ESC/POS printer** under Printer Type, then set the printer IP (or scan) under Settings.
2. Pair the tablet with the bridge's `TSP100IV-XXXXX` Bluetooth name and select it in the DoorDash app.

**Receipt prints upside down?** DoorDash sends the receipt upright and the bridge keeps the line order. A TM-m30III can be set to print upside down (for upright or wall installation). Turn that off in the printer's Web Config (`https://<printer-ip>` → Print Settings; the admin password is on the label under the printer) or with Epson's TM Utility app. Print a self-test (hold Feed while switching on) to confirm.

### Phase 2 — Native Star TSP Emulation (port 9100) — in progress
The bridge can also act as a Star WiFi printer: enable **Also act as a WiFi Star printer** in the web UI (Printer Type card; restarts the bridge). Apps that print to a Star printer over raw TCP port 9100 can then use the bridge's IP address. Data goes through the same parser as Bluetooth (status queries answered, print data forwarded in Star or generic mode), one client at a time.

Done:
- TCP server on port 9100 sharing the Bluetooth command path (`frontend.h`), replies sent back over TCP
- Jobs from TCP clients appear in the job log

Still to do (needs captures from a real Star LAN printer / app):
- Printer discovery: apps that search the network for Star printers won't find the bridge yet; enter its IP manually
- Any extra ports or status channels Star apps use besides 9100
- Testing with real WiFi Star apps

### Phase 3 — Web Config Improvements — done
- Firmware OTA updates
- Print job logging / debugging
- Live status, test print, admin password, mDNS name

### Bluetooth Classic only (RAM)

The bridge uses only Bluetooth Classic (SPP). With the controller in dual mode (`BTDM`, BLE enabled) the free heap with WiFi, Bluetooth and the web server running fell to a few hundred bytes. Print data from the tablet was then lost, and the web UI failed with "out of memory". `sdkconfig.defaults` selects `CONFIG_BTDM_CTRL_MODE_BR_EDR_ONLY` with `CONFIG_BT_BLE_ENABLED=n`, and `bt_spp_server.c` releases the BLE controller memory before init. Free heap is now about 30 KB. If you build with an existing `sdkconfig`, delete it so these defaults apply.

## Hardware

- **ESP32-DevKitC** or similar ESP32 board
- **Status LED G27** (optional) — a single WS2812 / SK6812 RGB LED (built in on the M5Stack ATOM Lite). GPIO configurable in menuconfig (`LED_GPIO`).
  - Solid green: printer reachable · 1 / 2 / 3 green blinks: WiFi up but no printer / WiFi connecting / WiFi failed
  - 3 blue blinks: waiting for a Bluetooth client · solid blue: client connected · green/blue flicker: data flowing
  - 3 red blinks: a print failed (printer offline) · red blink / solid red: setup AP mode without / with a client
- **Button G39** (optional) — connect a momentary push button between GPIO 39 and GND to force AP setup mode at boot. Input-only GPIOs 34-39 need an external pull-up resistor (e.g. 10kΩ to 3.3V) if used.

## Build & Flash

```bash
idf.py set-target esp32
idf.py menuconfig    # Configure setup button GPIO, AP SSID/channel (optional)
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Requires ESP-IDF 6.x (built with v6.1). On Windows, run `C:\esp\v6.1\esp-idf\export.ps1` in PowerShell first and use the COM port, e.g. `idf.py -p COM7 flash`. The M5Stack ATOM Lite's USB-serial chip fails at the default 460800 baud ("No more data to read from the serial port"): add `-b 115200`.

WiFi credentials and printer settings are configured through the web UI — no need to set them in menuconfig.

### Firmware updates over WiFi (OTA)

After the first USB flash of an OTA-capable build, later updates can be installed from the web UI (**Firmware** card): upload `build/star_tsp_bridge.bin`. The new firmware must run for 60 s without resetting to confirm itself; otherwise the bootloader returns to the previous firmware automatically.

**Upgrading from a build without OTA:** the partition table changed (one 2 MB app slot → two 1.94 MB slots), so flash once over USB with `idf.py -p PORT flash`. Saved settings are kept (NVS did not move). If you build with an existing `sdkconfig`, make sure `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y` is set (it is in `sdkconfig.defaults`).

## Web Interface

If WiFi is already configured, open `http://starbridge-xxxx.local/` (mDNS) or `http://<esp32-ip>/` in a browser. `XXXX` is the last 4 hex digits of the board's MAC address; the bridge also registers `StarBridge-XXXX` as its DHCP hostname, and shows its name at the top of the web page.

If no SSID is saved (first boot) or the setup button is held at boot, the ESP32 starts an open AP with SSID `StarBridge-Setup` (configurable) at `192.168.4.1`. Connect to it and navigate to `http://192.168.4.1/` to configure WiFi credentials.

### Page layout

- **Status** — one tile each for the tablet (Bluetooth), the main printer and the second printer: ready / can't reach it / needs attention, what the tablet is told (paper, cover...), and the second printer's last copy. Test print buttons for each printer. Refreshes every 3 s
- **Printers** — main printer and optional second printer: type (Star or Epson/ESC/POS), IP and port. **Find printers on the network** scans for port 9100 and shows each printer with its brand (from the MAC address) and **Use as main** / **Use as second** buttons. Typing a different IP forgets the old printer's MAC
- **Recent print jobs** — last 20 jobs with the main printer's result (printed / not confirmed / printer error / printer offline); download the raw bytes the tablet sent for the last job (first 8 KB) for troubleshooting. A job ends 2 s after the last print data; the tablet's once-a-second status polls do not start or extend a job (they are counted as status checks)
- **WiFi network** (folded) — network name and password; saving a new network restarts the bridge
- **Advanced** (folded) — model name reported to the tablet (Epson/ESC/POS main printer), always report paper present, minimum time between status checks, WiFi Star printer on port 9100 (beta)
- **Firmware update**, **Password**, **Reset** (folded) — as before. The admin password (8-63 characters) is asked by the browser on every visit (any user name) and stored as a salted hash. Setup AP mode never asks for it: hold the setup button at power-on and use Reset if the password is forgotten

The page is `main/index.html`, embedded in the firmware with `EMBED_TXTFILES`.

## License

MIT
