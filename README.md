# perseus-lite

A 50%-scale, 4-wheel skid-steer rover driven by Feetech ST3215 servos over
serial, with an optional servo manipulator arm. Hard-diverged fork of
[ROAR-QUTRC/perseus-v2](https://github.com/ROAR-QUTRC/perseus-v2).

## Quickstart

```bash
pixi run tui
```

Launches the keyboard-driven Mission Control TUI (SSH-friendly, no GUI required)
to start robot bringup, mock hardware, SLAM/Nav2, or Gazebo simulation, run
builds and tests, monitor live ROS topics, and inspect job logs (`1`–`4`/`Tab`
switch tabs, `Enter` launches, `q` quits and stops all jobs). See the
[Mission Control TUI guide](docs/source/home/perseus-lite-operation/mission-control-tui.md)
for the full key reference.

### First-time setup

If you're starting from a fresh clone:

```bash
# 1. Install Pixi (skip if already installed, then restart your shell)
curl -fsSL https://pixi.sh/install.sh | bash

# 2. Fetch dependencies and build the ROS 2 workspace
pixi install
pixi run -e default build

# 3. Launch the Mission Control TUI
pixi run tui
```

Or run common tasks directly without the TUI:

```bash
pixi run -e default bringup-mock   # launch with mock hardware (no rover needed)
pixi run -e default bringup        # launch on real rover hardware
pixi run -e simulation sim         # build and launch Gazebo simulation (x86_64)
```

## Pixi commands

Dev environment and builds are managed by [Pixi](https://pixi.sh). Run
`pixi install` once, then pick an environment and run commands in it with
`pixi run -e <environment> <command>` (or `pixi shell -e <environment>` to
enter it and drop the `-e` from then on).

### Environments

| Environment        | Select with                              | What it's for                                                         |
| ------------------ | ---------------------------------------- | --------------------------------------------------------------------- |
| `default`          | `pixi run -e default <command>`          | Base ROS 2 workspace: hardware, description, autonomy, input, sensors |
| `simulation`       | `pixi run -e simulation <command>`       | Adds Gazebo (`ros_gz_*`, `gz_ros2_control`) for simulating the robot  |
| `machine-learning` | `pixi run -e machine-learning <command>` | Adds CUDA toolkit + `onnxruntime-cpp` (GPU) for `perseus_vision`      |
| `docs`             | `pixi run -e docs <command>`             | Sphinx documentation build toolchain                                  |
| `format`           | `pixi run -e format <command>`           | `treefmt` + formatters (clang-format, ruff, prettier, etc.)           |

### Commands (once you're in an environment)

Which packages `build`/`build-test`/`test` cover depends on the environment
(see the table above) — `default` skips `perseus_lite_simulation`,
`perseus_lite_missions` and `perseus_vision`, `simulation` includes
`perseus_lite_simulation` + `perseus_lite_missions`, `machine-learning`
includes `perseus_vision`. All builds use `CMAKE_BUILD_TYPE=RelWithDebInfo`
(set in `software/ros_ws/colcon_defaults.yaml`), which also enables `-Werror`.

| Command                     | Environment(s)                              | What it does                                                            |
| --------------------------- | ------------------------------------------- | ----------------------------------------------------------------------- |
| `pixi run tui`              | `default`, `simulation`, `machine-learning` | Launch the interactive Mission Control TUI (`perseus_lite_tui`)         |
| `pixi run build`            | `default`, `simulation`, `machine-learning` | `colcon build` the workspace                                            |
| `pixi run build-test`       | `default`, `simulation`, `machine-learning` | Same build, with `-DBUILD_TESTING=ON`                                   |
| `pixi run test`             | `default`, `simulation`, `machine-learning` | `colcon test` the env's CI test set (see `pixi.toml` for the policy)    |
| `pixi run build-arm-teleop` | `default`, `simulation`, `machine-learning` | Plain-CMake build of `software/arm-teleop-direct` (not a ROS package)   |
| `pixi run bringup`          | `default`, `simulation`, `machine-learning` | Launch the robot (`perseus_lite.launch.py`) — real hardware             |
| `pixi run bringup-mock`     | `default`, `simulation`, `machine-learning` | Same launch, with mock hardware (`use_mock_hardware:=True`)             |
| `pixi run clean`            | `default`, `simulation`, `machine-learning` | Remove `build/`, `install/`, `log/` from the colcon workspace           |
| `pixi run sim`              | `simulation`                                | Build, then launch the full Gazebo simulation (`perseus_sim.launch.py`) |
| `pixi run docs`             | `docs`                                      | Build the Sphinx documentation site                                     |
| `pixi run fmt`              | `format`                                    | Apply formatting across the repo (`treefmt`)                            |
| `pixi run fmt-check`        | `format`                                    | Check formatting without writing changes (CI mode)                      |

See `pixi.toml` for the full environment/dependency definitions and
`CLAUDE.md` for build details, migration notes, and known issues.

## Documentation

Full documentation is located [here](https://dingooz.github.io/perseus-lite/)

## CI/CD Status

[![CI](https://github.com/DingoOz/perseus-lite/actions/workflows/all.yaml/badge.svg)](https://github.com/DingoOz/perseus-lite/actions/workflows/all.yaml)
