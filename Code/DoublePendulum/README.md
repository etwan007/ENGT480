# Double swing-up

## Run

```shell
cd ~/ENGT480
uv run PythonMaster.py --list
uv run PythonMaster.py --path same_4.0s
```
## Plans

| `--path`              | Time  | Cart    | Speed    | Accel    | Twin: caught first try                                        |
| --------------------- | ----- | ------- | -------- | -------- | ------------------------------------------------------------- |
| `same_4.0s` (default) | 4.0 s | ±300 mm | 0.68 m/s | 4.7 m/s² | 33/33                                                         |
| `same_3.5s`           | 3.5 s | ±300 mm | 0.71 m/s | 5.1 m/s² | 33/33                                                         |
| `same_3.0s`           | 3.0 s | ±290 mm | 0.75 m/s | 6.4 m/s² | 30/33 (fails at arm-2 inertia +10 %)                          |
| `whip_4.5s`           | 4.5 s | ±219 mm | 0.70 m/s | 4.9 m/s² | 28/33 (fails at arm-2 inertia +10 %, some at arm-2 mass -4 %) |
| `whip_3.5s`           | 3.5 s | ±300 mm | 0.75 m/s | 6.6 m/s² | 27/33 (fails at arm-2 inertia ±10 %)                          |
| `whip_3.0s`           | 3.0 s | ±263 mm | 0.75 m/s | 7.7 m/s² | 23/33 (fails at arm-2 inertia ±10 %, arm-2 mass -4 %)         |
| `folded_4.5s`         | 4.5 s | ±213 mm | 0.75 m/s | 6.8 m/s² | 24/33 (fails at arm-2 inertia ±10 %, arm-2 mass -4 %)         |

## Debug Sensor

```shell
uv run AngleSensorDiagnostic.py
```
