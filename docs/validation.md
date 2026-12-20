# Software validation, 20 December 2026

**Ready for isolated bench investigation.** No test connected to the
physical mower, ran the inverter, measured braking or enabled a blade. The two
long ROS tests shared a Docker host and both experienced unexpected timing gaps.
An uninterrupted outdoor run has yet to be demonstrated.

## UART-only build and BMI160 update

The updated ESP32 and STM32 builds passed. PlatformIO reported 23,856 bytes
of flash and 2,252 bytes of static RAM for the STM32. The linked image included
the USART2 receiver and passed the check for alternate command interfaces.
The idle test covered two simulated 30-minute intervals of low-speed commands,
clock wrap and shutdown after neutral.

All 16 Python unit tests passed, along with the C++ bridge tests and 250,000
loopback cycles including 1,000 injected stops. The ARM64 Jazzy suite passed
with simulated BMI160 FIFO bursts, calibration, timestamps, overflow and
reconnection. It also exercised the MPU6050, serial faults, mapping, survey,
and a three-segment Nav2 route. No Pi or physical IMU was connected.
The longer endurance results below apply to the earlier revision.

## Earlier build and regression checks

The firmware came from [9b172ac](https://github.com/Zando777/AutoMo/commit/9b172ac).
Both PlatformIO builds succeeded from a fresh checkout. The control and sensor
suite was rerun against [076d3a8](https://github.com/Zando777/AutoMo/commit/076d3a8)
on Ubuntu 24.04 ARM64 in Docker with ROS 2 Jazzy. The machine was an ARM64 Mac,
so these results do not establish CPU load, timing or thermal performance on a Pi.

| Check | Result |
| --- | --- |
| ESP32 DevKit firmware | Built. 270,061 bytes flash and 21,696 bytes static RAM reported by PlatformIO. |
| Optional STM32F103RC profile | Built. 36,276 bytes flash and 2,700 bytes static RAM. Upstream motor gains and current limits retained. |
| Python unit tests | 9 passed, including layout recognition, scan direction, gyro conversion, odometry wrap and polygon clearance |
| ESP32 protocol | 10,000 randomized trials passed, plus corruption and timeout tests |
| Native accelerated loopback | 250,000 cycles with 1,000 injected stops |
| USB pseudo-terminal | Start disarmed, arm at neutral, stale or missing commands, invalid speeds, lost status, lost board feedback, deliberate executor stall and explicit disarm passed |
| Sensor nodes | LD06 recovery after bad CRC, gyro bias subtraction and conversion, frozen sample timeout passed with synthetic inputs |
| Mapping and navigation | SLAM Toolbox, map server, AMCL and controller server reached active states in their respective launches |
| Survey | Map clicks, exclusion, undo, path preview and refusal to overwrite passed |
| Short Nav2 run | Obstacle and high pose uncertainty each cancelled motion. After explicit restarts, a three-segment path completed and disarmed. |

## Endurance findings

**Firmware loopback.** A wall-clock paced run from 10:17 to 15:02 UTC exercised
the MCU parsers and command shaper at 50 Hz for 4 h 45 min. It completed 855,000
cycles and 3,420 injected stops. Inputs included host silence, corrupted feedback,
lost UART commands and motor inhibit. The fixture drove synthetic counter values
and checked the command output. It did not run the motor current loop or hardware ISR.

**ROS serial.** A 4 h 20 min test exercised the real drive node, simulated
ESP serial transport and alternating interruptions. All 524 recovery iterations
reached neutral with no spontaneous restart. Three additional disarms occurred
during the run, two from status timeouts and one from a USB backlog. These were
virtual serial devices. The results cannot identify an electrical fault on the mower.

**Coverage.** A fictional 24 × 26 m garden with a 4 × 4 m exclusion produced
94 strips and 221 path segments totalling 1,809.8 m. An initial run stopped on
segment 2 with a stale controller command. A second run from the beginning stopped
on segment 146 with a stale transform. The fixture was explicitly repositioned
at the start of segment 146 and completed the remaining 75 segments. The end
position and disarm assertions passed. The test used injected ground-truth pose,
a synthetic map and ideal velocity tracking. All segments were exercised across
runs. The full route did not complete in one uninterrupted attempt.

Both route interruptions coincided with a separate serial timeout within
0.2 seconds. This suggests a shared host delay. The root cause is unconfirmed.
Watchdog thresholds were retained. The subsequent diagnostic update records the
largest polling and status gaps for the last armed interval. In the fresh-checkout
test, dropping USB reports gave 5.7 ms polling and 120.1 ms status gaps. Stalling
the executor gave 324.6 ms and 334.6 ms respectively. Use both measurements on
the Pi to separate scheduling delays from transport symptoms.

## What remains on the actual rover

1. [Identify the board's existing telemetry](drive.md) before changing firmware.
   Verify the UART port, count direction, wheel scale and command echo.
2. Test with the chassis secured and cutters physically disconnected. Record the
   stop response, supply quality, USB continuity and load temperatures.
3. [Measure the chassis and sensor mounts](commissioning.md), survey the walled
   yard and compare pose and cross-track errors on real grass in shade and sun.
4. Validate independent stopping, lift and contact protection, containment and
   prevention of unintended restart before any cutting trial.

See [reproduction steps](testing.md) for the software fixtures.
