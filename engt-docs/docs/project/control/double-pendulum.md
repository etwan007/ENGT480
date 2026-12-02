---
title: Double-pendulum controller
description: Set up and launch the Double-pendulum controller.
sidebar_position: 2
---

# Single-pendulum controller

The active single-pendulum controller is in `Code/DoublePendulum/`. Its `pyproject.toml` and `uv.lock` define the Python environment.

## Requirements

- Python 3
- [`uv`](https://docs.astral.sh/uv/)
- Git

## Set up the environment

From `Code/DoublePendulum/`, install the locked dependencies:

```sh
uv sync --locked
```

## Run the controller

From the same directory, start the controller with:

```sh
uv run PythonMaster.py
```

For the API contract and reading fields, see the [Sensor Client API](../firmware/sensor/sensor-client.md) and [Sensor Server data](../firmware/sensor/sensor.md).
