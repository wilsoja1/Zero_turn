# Software validation

The software checks do not establish that the mower can stop safely. No board
was flashed and no physical mower commands were sent during this validation.

## Environments

The test tools are installed locally under the ignored `.venv/` directory:

- `.venv/`: Python 3.11, pytest 9.1.1, pyserial 3.5, PlatformIO 6.2.0.
- `.venv/platformio-core/`: native platform 1.2.1, Unity 2.6.1, STM32 platform
  20.0.0, Arduino STM32 3.0.0, ARM GCC 12.3.1.
- `.venv/ros-kilted/`: isolated RoboStack ROS 2 Kilted, Python 3.12,
  rclpy 9.1.5, Cyclone DDS, colcon 0.19.0, and setuptools 79.0.1.

Setuptools is pinned in the ROS environment because colcon 0.19's
`--symlink-install` uses legacy `develop --editable` options removed in
setuptools 80 and later. See the [upstream colcon issue](https://github.com/colcon/colcon-core/issues/696).

## Run the existing firmware and Python unit tests

From the repository root:

```bash
source .venv/bin/activate
export PLATFORMIO_CORE_DIR="$PWD/.venv/platformio-core"
(cd ros2_ws/src/fastrak_control && python -m pytest -v -rx)
pio test -d firmware -e native
pio run -d firmware -e nucleo_g474re
```

In the basic Python environment the ROS integration module is skipped. The
firmware control tests require `test_build_src = yes` in `platformio.ini`;
without it the protocol tests run but the control tests fail to link.

## Run all host tests with ROS

From the repository root, using the installed isolated environment:

```bash
export XDG_CACHE_HOME="$PWD/.venv/cache"
export ROS_LOG_DIR="$PWD/.venv/ros-logs"
export ROS_DOMAIN_ID=187
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

.venv/bin/micromamba --no-rc --root-prefix "$PWD/.venv/mamba" run \
  --prefix "$PWD/.venv/ros-kilted" --cwd ros2_ws/src/fastrak_control \
  python -m pytest -v -rx

.venv/bin/micromamba --no-rc --root-prefix "$PWD/.venv/mamba" run \
  --prefix "$PWD/.venv/ros-kilted" --cwd ros2_ws \
  colcon build --symlink-install --packages-select fastrak_control
```

Local DDS sockets and pseudo-terminal access must be permitted by the execution
environment. The peer supplies telemetry frames; it does not run MCU firmware
or model a physical linkage.

To recreate the isolated ROS installation, follow the
[RoboStack Micromamba guide](https://robostack.github.io/micromamba.html), using
the `conda-forge` and `robostack-kilted` channels and this package set:

```text
ros-kilted-rclpy ros-kilted-geometry-msgs ros-kilted-diagnostic-msgs
ros-kilted-std-srvs ros-kilted-launch-ros ros-kilted-ament-index-python
pyserial pytest colcon-common-extensions setuptools=79.0.1
```

The tested RoboStack `colcon-common-extensions` package omitted
`colcon-notification`, although its Python metadata requires it. If `pip check`
reports that omission, install `colcon-notification` with the ROS environment's
Python. Both local Python environments passed dependency checks after setup.

## Findings from 2026-09-09

- Original Python suite: **32 passed**.
- Native firmware suites: **22 passed** (16 control, 6 protocol).
- Expanded ROS host suite: **39 passed, 2 expected failures**. This includes
  the original 32 tests and 9 new integration checks.
- Nucleo G474RE firmware: **build passed**, 32,032 bytes flash and 4,544 bytes
  RAM with the existing USB configuration.
- ROS package: **`colcon build --symlink-install` passed** after pinning the
  compatible setuptools version.

The two strict `xfail` cases reproduce unresolved safety-related bugs:

1. Immediately after opening serial, the bridge can accept an arm request
   before any valid MCU telemetry has arrived.
2. NaN velocity input becomes nonzero motion through the host's clamp logic.

These expected failures are visible test evidence, not approval to operate.
After fixing either bug, remove its marker; strict mode flags an unexpected
pass so the review finding cannot silently disappear.

The compiled firmware also exposes a separate integration issue:
`PIO_FRAMEWORK_ARDUINO_ENABLE_CDC=0` still **enables** USB CDC because the
framework build script checks for the define's presence. Inspection of the ELF
confirmed `SerialUSB` / `USBSerial` symbols rather than the documented ST-LINK
UART route. The board build passes, but the serial configuration must be
corrected and physically verified before following the wiring instructions.

## Fixes from 2026-12-08

All three findings above are fixed.

1. **Arm before telemetry.** Opening serial no longer stamps the telemetry clock
   as fresh, so `/fastrak/arm` refuses until a real telemetry frame arrives on
   that connection.
2. **NaN velocity.** Non-finite `/cmd_vel` values (NaN or ±inf) are now an
   explicit zero command with a throttled error log. `mix_twist` also returns
   zero for non-finite input as a backstop.
3. **USB CDC.** The `PIO_FRAMEWORK_ARDUINO_ENABLE_CDC` flag was removed from
   `platformio.ini`, so `Serial` is LPUART1 to the ST-LINK VCP. The rebuilt ELF
   has no `USBSerial`/`SerialUSB`/`USBD_CDC` symbols and does contain
   `LPUART1_IRQHandler`.

Results after the fixes:

- ROS host suite: **45 passed, 0 expected failures**. The two former `xfail`
  cases now pass unmarked, and four parametrized non-finite mixer cases were
  added.
- Native firmware suites: **22 passed**.
- Nucleo G474RE firmware: **build passed**, 25,336 bytes flash and 1,840 bytes
  RAM without the USB stack.

The serial route is confirmed only from the build. It still has to be
confirmed on the board: flash it and check that telemetry frames show up on
`/dev/ttyACM0`, for example with `tools/protocol_smoke_test.py`.

The low-speed scaling, automatic resumption after command expiry, mechanical
feedback, and independent shutdown concerns from the design review remain
unresolved. The command-expiry test verifies a zero requested command; it does
not prove immediate physical stopping or require an explicit rearm.
