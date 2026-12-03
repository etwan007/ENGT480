---
title: Double-pendulum controller
description: Set up and launch the Double-pendulum controller.
sidebar_position: 3
---

# Double-pendulum controller

The active Double-pendulum controller is in `Code/DoublePendulum/`. Its `pyproject.toml` and `uv.lock` define the Python environment.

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
uv run PythonMaster.py --list
uv run PythonMaster.py --path same_4.0s
```

## Debug Sensor

```shell
uv run AngleSensorDiagnostic.py
```

For the API contract and reading fields, see the [Sensor Client API](../firmware/sensor/sensor-client.md) and [Sensor Server data](../firmware/sensor/sensor.md).
