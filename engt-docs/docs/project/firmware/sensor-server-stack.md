---
description: Build and flash the ESP32 sensor and ESP-NOW gateway, then build and run Sensor Server.
sidebar_position: 5
---

import Tabs from '@theme/Tabs';
import TabItem from '@theme/TabItem';

# Build and Flash the Sensor Server Stack

## Required Package checklist

- [ ] **uv** to install PlatformIO Core (`pio`) and esptool for building and flashing the ESP32 sensor and gateway firmware. Run `uv tool install platformio` and `uv tool install esptool`; PlatformIO downloads and manages the ESP-IDF toolchain for these projects.
- [ ] **Rust and Cargo** to build the Sensor Server binary on the target Linux machine.
- [ ] **Linux with systemd** to install and run Sensor Server as a system service.
- [ ] **USB serial driver and device access** for the ESP32 boards during flashing and for the gateway when connected to the server. On Linux, the service user needs access to the serial device, commonly through the `dialout` group.

This guide covers the three projects under `Code/Wireless/` that make up the current sensor path:

| Project                      | Target                                     | Purpose                                                                                                                                                 |
| ---------------------------- | ------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `sensor-server-esp-firmware` | Seeed XIAO ESP32-C6, ESP32-C3, or ESP32-C5 | Reads one MT6701 and sends V3 packets over ESP-NOW (default) or Wi-Fi / UDP.                                                                            |
| `esp-now-gateway`            | Seeed XIAO ESP32-C6 or ESP32-C3            | Bridges ESP-NOW packets to the host over USB serial or UART.                                                                                            |
| `sensor-server`              | Host computer or Raspberry Pi              | Receives gateway serial or UDP packets and serves the Sensor Client WebSocket API. This is host software; it is built and run, not flashed to an ESP32. |

The ESP projects use PlatformIO with the ESP-IDF framework. Install PlatformIO Core and a USB data cable. The first build downloads the required ESP-IDF toolchain and can take several minutes. Run `pio` commands from the relevant project directory.

## Sensor ESP32: build and flash

Connect the MT6701 to the XIAO board's 3V3 and GND pins, and connect SDA/SCL to D4/D5. The firmware configures the corresponding GPIOs for each supported board. Use a 3.3 V-compatible breakout with I2C pull-ups.

From `Code/Wireless/sensor-server-esp-firmware`, copy the example configuration to the ignored local configuration file:

```sh
cp src/config.example.h src/config.h
```

Edit `src/config.h` before building. The defaults select ESP-NOW on channel 1:

```c
#define SENSOR_ESPNOW_CHANNEL 1
#define SENSOR_USE_ESPNOW 1
```

The channel must match the gateway channel. ESP-NOW uses unencrypted broadcast and does not need Wi-Fi credentials. For direct Wi-Fi / UDP, set `SENSOR_USE_ESPNOW` to `0`, then set `SENSOR_WIFI_SSID`, `SENSOR_WIFI_PASSWORD`, `SENSOR_SERVER_IPV4`, and `SENSOR_SERVER_PORT` to match the server's UDP listener.

Build and upload to the connected board by selecting its PlatformIO environment:

```sh
pio run -e seeed_xiao_esp32c6
pio run -e seeed_xiao_esp32c6 -t upload
```

Use `seeed_xiao_esp32c3` or `seeed_xiao_esp32c5` for the other boards. To build without flashing, run only the first command. PlatformIO normally detects the connected serial port; if detection is ambiguous, specify it with `--upload-port`:

```sh
pio run -e seeed_xiao_esp32c6 -t upload --upload-port COM7
```

On Linux, use the device path instead, for example `/dev/ttyACM0` or a stable `/dev/serial/by-id/...` path. If the board does not enter the bootloader automatically, hold its BOOT button while connecting/resetting it, release it when upload begins, and retry. To view the sensor station MAC and startup messages, open the monitor after upload:

```sh
pio device monitor -e seeed_xiao_esp32c6
```

Record the station MAC printed by the firmware; the server's `[devices]` mapping uses this sensor MAC, not the gateway MAC.

## ESP-NOW gateway: build and flash

Connect the XIAO ESP32-C6 or ESP32-C3 gateway to the computer by USB. From `Code/Wireless/esp-now-gateway`, create the local configuration:

```sh
cp src/config.example.h src/config.h
```

Edit `src/config.h`. The checked-in example defaults to ESP-NOW channel **11**, while the sensor example defaults to channel **1**. Set `GATEWAY_ESPNOW_CHANNEL` to the same channel as `SENSOR_ESPNOW_CHANNEL` on every sensor. A mismatch prevents communication.

The default `GATEWAY_SERIAL_USB 1` uses native USB Serial/JTAG for binary traffic to the host. Build and upload with the desired board environment:

```sh
pio run -e seeed_xiao_esp32c6
pio run -e seeed_xiao_esp32c6 -t upload
```

The gateway also supports `seeed_xiao_esp32c3`. Specify `--upload-port COM7` on Windows or the appropriate `/dev/...` device path on Linux if auto-detection does not find the board. If upload cannot connect, enter the board's ROM bootloader with its BOOT button and retry.

For an external 3.3 V USB-UART adapter instead of native USB, set `GATEWAY_SERIAL_USB` to `0` and wire gateway TX GPIO16 to adapter RX, gateway RX GPIO17 to adapter TX, and connect grounds. Set the UART speed and pins as needed using the `GATEWAY_UART_*` definitions. Use 921600 baud, 8N1, no flow control by default. Keep console logs on UART0; do not run a serial monitor on the gateway's binary data port while Sensor Server is using it.

## Build and deploy Sensor Server with systemd

Install Rust with Cargo, then from `Code/Wireless/sensor-server` create a machine-local config file:

```sh
cp config.example.toml config.toml
```

Choose the transport used by this Sensor Server instance. ESP-NOW is the default configuration.

<Tabs>
	<TabItem value="espnow" label="ESP-NOW" default>
		Set `server.mode = "espnow"`, set `[gateway].serial` to the gateway's host port (for example `/dev/serial/by-id/...`), and map each sensor station MAC to a logical name in `[devices]`.
	</TabItem>
	<TabItem value="udp" label="Wi-Fi / UDP">
		Set `server.mode = "udp"`, configure `server.bind_address`, and set the sensor firmware's Wi-Fi / UDP settings to that host address and port.
	</TabItem>
</Tabs>

The local `config.toml` is ignored by Git.

From `Code/Wireless/sensor-server`, build a release binary for the target Linux server:

```sh
cargo build --release
sudo install -m 0755 target/release/sensor-server /usr/local/bin/sensor-server
```

Edit `config.toml` with the server mode, gateway serial path, and sensor MAC mappings. The example runs as the existing `pi` user. Install the configuration so that user can read it:

```sh
sudo install -d -m 0755 /etc/sensor-server
sudo install -m 0640 -o root -g pi config.toml /etc/sensor-server/config.toml
```

Create `/etc/systemd/system/sensor-server.service`. 

:::info

The example runs as `pi` and uses the common `dialout` group for gateway serial access; replace the user or group with those used by your Linux server if needed:

:::

```ini
[Unit]
Description=Sensor Server
Wants=network-online.target
After=network-online.target

[Service]
Type=simple
User=pi
Group=pi
SupplementaryGroups=dialout
WorkingDirectory=/var/lib/sensor-server
StateDirectory=sensor-server
ExecStart=/usr/local/bin/sensor-server --config /etc/sensor-server/config.toml
Restart=on-failure
RestartSec=2

[Install]
WantedBy=multi-user.target
```

The config file is root-owned and readable by `pi`. It contains server settings and sensor MAC mappings, not Wi-Fi credentials. `StateDirectory` creates `/var/lib/sensor-server` for the service. Ensure the selected supplementary group grants access to the gateway serial device. Prefer a stable `/dev/serial/by-id/...` path for `[gateway].serial` on Linux.

Load the unit and enable it at boot:

```sh
sudo systemctl daemon-reload
sudo systemctl enable --now sensor-server.service
sudo systemctl status sensor-server.service
```

View service logs and control the process with:

```sh
sudo journalctl -u sensor-server.service -f
sudo systemctl restart sensor-server.service
sudo systemctl stop sensor-server.service
```

After changing the binary or `/etc/sensor-server/config.toml`, restart the service. The WebSocket API defaults to `ws://127.0.0.1:8765/ws`. The server's `[gateway].baud_rate` applies only to an external UART adapter; native USB ignores physical baud rate.

## Flashing checklist

1. Flash each sensor with the correct PlatformIO environment and note its station MAC.
2. For ESP-NOW, confirm the sensor and gateway channels match. Connect the gateway to the host and use `server.mode = "espnow"`.
3. Add each sensor's station MAC to the server's `[devices]` mapping.
4. Start Sensor Server and confirm it reports sensor registrations and incoming samples.

The sensor-side protocol and transport configuration are described in the README files in `Code/Wireless/sensor-server-esp-firmware/`, `Code/Wireless/esp-now-gateway/`, and `Code/Wireless/sensor-server/`.
