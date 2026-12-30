# Zekeeparm OpenPI

This integration uses [Physical Intelligence OpenPI](https://github.com/Physical-Intelligence/openpi)
and the [IMETA-Robotics fork](https://github.com/IMETA-Robotics/openpi). See [LICENSE](LICENSE)
and [LICENSE_GEMMA.txt](LICENSE_GEMMA.txt).

For installation, data conversion, training and deployment, follow the
[Zekeeparm guide](../../src/zekeep_embodied/docs/pi05.md). Run the commands from the Zekeeparm root.

| Model | Training and synchronous inference | RTC server |
| --- | --- | --- |
| π0 | `pi0_base_full_zekeep` | `pi0_rtc_inference_zekeep` |
| π0.5 | `pi05_base_full_zekeep` | `pi05_rtc_inference_zekeep` |

The robot uses six joint targets and a gripper target in absolute motor radians.
The policy maps `cam_high` and `cam_right_wrist` to the base and wrist images.
The model uses a masked placeholder for its third image slot and pads the seven motor values to 32 dimensions.

Use `./tools/pi05-model.sh` for `doctor`, `convert`, `stats`, `train`, `eval-dataset`, `eval-real`, `serve` and `rtc`.
For RTC, start `serve` with the trained checkpoint, then run `rtc` on the robot computer.
The client is [zekeep_rtc.py](scripts/inference_python/zekeep_rtc.py).
The default camera setup and gripper guard come from `src/zekeep_embodied`.
The controller uses `zekeeparm_SDK` and the joint limits in `src/zekeep_bringup/config/zekeep_hardware.yaml`.

Run the offline adapter checks in this directory with `.venv/bin/python -B examples/zekeeparm/test_zekeep_openpi.py`.
