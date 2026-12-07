---
description: Install the tools used to develop and build project software.
sidebar_position: 3
---

# Build Environment

The project uses `uv` for Python environments and command-line tools, PlatformIO for ESP32 firmware, and Rust/Cargo for Sensor Server. Install only the toolchain needed for the software you plan to build. For repository setup and cloning, see [Setup Project](./project-setup.md).

## Base tools

Install Git and `uv` on Linux:

```bash
sudo apt install git curl
curl -LsSf https://astral.sh/uv/install.sh | sh
```

Restart the shell or reload its environment, then check that `uv` is available:

```bash
uv --version
```

## PlatformIO tools

Install PlatformIO Core and esptool as isolated `uv` tools:

```bash
uv tool install platformio
uv tool install esptool
pio --version
```

The repository setup script runs these install commands:

```bash
./Tools/mcu-build/setup-pio.sh
```

PlatformIO downloads the ESP-IDF toolchain and board support packages when you first build an ESP32 project. See [Sensor Server firmware build and flash](../firmware/sensor-server-stack.md) for the sensor and gateway commands.

## Python environments

Python dependencies are declared in each project's `pyproject.toml`. Run `uv` from that project directory. The Single Pendulum project has a lockfile, so use the locked environment:

```bash
cd Code/SinglePendulum
uv sync --locked
```

The Double Pendulum project does not currently include a `uv.lock` file:

```bash
cd Code/DoublePendulum
uv sync
```

Both controller projects use `Code/Global` as an editable local dependency. `uv` resolves it from their project configuration; do not install `Code/Global` separately for these environments.

## Rust and Cargo

Install Rust with `rustup`, which also installs Cargo. The official [Rust installation guide](https://rust-lang.org/tools/install/) provides instructions for Linux and other platforms. On Linux, the installation command is:

```bash
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
```

Check the toolchain:

```bash
rustc --version
cargo --version
```

The Sensor Server's Rust dependencies are described in `Code/Wireless/sensor-server/Cargo.toml` and pinned in `Cargo.lock`. Build it from its project directory:

```bash
cd Code/Wireless/sensor-server
cargo build --release
```
