"""Inspect Sensor Server readings for both double-pendulum arms."""

import time

from Global.hardware_config import load_config
from Global.sensor_angle_source import SensorAngleSource

SENSOR_NAMES = ("sensor_1", "sensor_2")
PRINT_INTERVAL_S = 0.2
MAX_AGE_US = 100_000


def main():
    config = load_config()
    source = SensorAngleSource(uri=config.sensor_ws_url, sensors=SENSOR_NAMES)
    print("Motor power OFF. Connecting to Sensor Server for sensor_1 and sensor_2.", flush=True)
    source.start(settle_time=3.0)
    started = time.monotonic()
    next_print = started
    try:
        while True:
            now = time.monotonic()
            if now >= next_print:
                fields = []
                for name in SENSOR_NAMES:
                    sample = source.latest(name)
                    if sample is None:
                        fields.append(f"{name}: no reading")
                    else:
                        status = "stale" if sample.age_us > MAX_AGE_US else "valid"
                        fields.append(
                            f"{name}: {status} angle={sample.angle!r} rad_s={sample.rad_s!r} "
                            f"age_us={sample.age_us} seq={sample.seq} timestamp_us={sample.timestamp_us}"
                        )
                print(f"[{now - started:6.1f}s] " + " | ".join(fields), flush=True)
                next_print = now + PRINT_INTERVAL_S
            time.sleep(0.01)
    finally:
        source.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped.", flush=True)
