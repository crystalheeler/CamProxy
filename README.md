# CamProxy

Custom ESP-IDF firmware (no ESPHome) for an **AI-Thinker ESP32-CAM** that is both:

- an IP camera: **RTSP** (MJPEG over RTP, RFC 2435, TCP or UDP), **MJPEG** stream and JPEG snapshots, and
- a **Home Assistant Bluetooth proxy** with active connections, speaking the ESPHome native API
  (port 6053), so Home Assistant adopts it through its built-in ESPHome integration.

The firmware contains **no secrets**. WiFi credentials, the API encryption key, the device name and
the update password all live in the board's own flash (NVS), set up after flashing. One generic
binary works for every board.

## Supported hardware

**Designed for and tested only on the ESP-32S "ESP32-CAM" kit:** the AI-Thinker ESP32-CAM
(ESP32-S module, OV2640 camera, 4 MB PSRAM, 4 MB flash) mounted on the ESP32-CAM-MB USB base
(CH340 USB-serial, microSD slot). Pin assignments, PSRAM settings and the partition table all
assume that board. Other ESP32 boards are untested and may not work.

## Getting started

1. **Flash** `camproxy-<version>-factory.bin` from the release at offset `0x0` over USB, for
   example `esptool.py --chip esp32 -p COMx write_flash 0x0 camproxy-1.1.4-factory.bin`, or with a
   browser-based ESP flasher.
2. **Set up WiFi.** With no WiFi stored, the board opens an open hotspot named
   `CamProxy-xxxxxx`. Join it and a setup page opens (or browse to `http://192.168.4.1`). Choose
   your network, enter its password, a device name, and an **update password** (12+ characters).
   The board saves this and restarts onto your network. The hotspot only exists while no WiFi is
   stored; it never reappears on its own after that.
3. **Add it to Home Assistant.** It's discovered as an ESPHome device. On first connection Home
   Assistant generates an API encryption key and sends it to the board over an encrypted
   (zero-PSK Noise) handshake. From then on the API is Noise-encrypted with that key only.

## Features

| Port | Service |
|------|---------|
| 6053 | ESPHome native API: device info, camera entity, restart button, log streaming, BLE raw advertisements, active GATT connections (3 slots). Noise-encrypted once Home Assistant has provisioned the key |
| 554  | RTSP, any path, e.g. `rtsp://<device>/stream` |
| 81   | MJPEG stream `/stream`, snapshot `/capture` |
| 80   | Web: `/`, `/status`, `/capture`, `/snapshot.jpg`; password-protected `/logs`, `/crash`, `POST /update`, `POST /reboot`, `POST /testhang` |
| 3232 | ESPHome OTA protocol v2 with SHA256 password auth (ESPHome tools and Builder "Install wirelessly" work with the update password) |

Advertises `_esphomelib._tcp`, `_http._tcp` and `_rtsp._tcp` over mDNS.

### Security

- No WiFi password, API key or update password is compiled into the firmware.
- The API key is set by Home Assistant over an encrypted channel, never typed or sent in the clear.
  Once set, plaintext and zero-key connections are refused.
- Firmware updates (port 3232 and `/update`), `/reboot`, `/logs` and `/crash` require the update password.
  Updates are refused entirely if no update password is set.
- The camera streams (RTSP, MJPEG, snapshots) are not password-protected; keep the board on a
  trusted network.

### Safety

- The partition table matches ESPHome's (two 0x1C0000 app slots), so you can OTA between this
  firmware and ESPHome in either direction.
- Bootloader rollback: a new image marks itself valid only after WiFi is up and HA has connected
  (or after 5 minutes). If it is still unverified at 7 minutes, it reboots into the previous image.
- The camera is stopped during a firmware update (camera DMA during flash writes can crash the
  ESP32) and comes back after the restart.
- Watchdog reboots: WiFi down 15 minutes, or no API client for 15 minutes.
- Crash recorder: if the firmware panics, the reason, task, PC and a backtrace are kept in RTC
  memory, and the log buffer is kept in PSRAM. After the restart they are saved and shown at
  `/crash` (`/status` shows `crash_recorded`). Decode the backtrace with
  `xtensa-esp32-elf-addr2line -pfiaC -e build/camproxy.elf <addresses>` from the same build.
- Hang watchdog (1.1.3): a separate task checks that the main loop and the network stack (lwIP's
  tiT task) keep running. If either is silent for a minute, it writes every task's state and
  backtrace into the log and restarts the board through the crash recorder, so `/crash` shows which
  task was stuck and where. The log also gets an "alive" line every 10 minutes.
  `POST /testhang` (main loop) or `POST /testhang?net` (network task) freezes the board on purpose
  to test this; it restarts within about 1.5 minutes.

## Updating over WiFi

- ESPHome OTA on port 3232 with the update password, or
- `curl -u admin:<update password> --data-binary @camproxy.bin http://<device>/update`

Use the plain `camproxy-<version>.bin` (app image) for updates, not the factory image.

## Build

Requires ESP-IDF v5.5.

```sh
IDF_COMPONENT_MANAGER=0 idf.py build
```

`components/` vendors `esp32-camera`, `esp_jpeg` and `mdns` (each keeps its own LICENSE).
`esp32-camera/CMakeLists.txt` was changed to require `esp_jpeg`.

### Migrating a board that already has older firmware

A board running firmware that had WiFi compiled in has nothing in NVS yet, so a generic build would
boot into setup-hotspot mode. To move it over without touching it, copy
`main/migrate_secrets.h.example` to `main/migrate_secrets.h`, fill it in, build, and OTA that build
once: on first boot it copies the values into NVS. Then OTA the generic build. Never publish or
commit a build made with `migrate_secrets.h` (it is in `.gitignore`).

## Host tests

`host/` builds the API server against a fake backend on Linux; `host/test_api.py` drives it with
`aioesphomeapi`, the same library Home Assistant uses.
