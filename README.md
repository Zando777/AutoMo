# AutoMo

> **Development build for supervised rover trials.** Physically isolate both cutter supplies
> and remove cutting elements before commissioning. This software does not control blades,
> detect lift or bumper contact, or replace an independent emergency stop.

[Commission the rover](docs/commissioning.md) · [Diagnose the link](docs/drive.md) · [Test the software](docs/testing.md) · [Validation results](docs/validation.md)

This branch targets a Raspberry Pi 4 with 8 GB, Ubuntu Server 24.04 arm64 and ROS 2 Jazzy.
There is one drive path. Both links run at **115200 baud, 8N1**.

```text
Pi 4 (ROS 2) <-- USB serial --> ESP32 <-- UART2 --> STM32 USART2 (FOC speed control)
```

The ESP32 supervises drive commands and feedback. The LD06 connects to a second
USB serial port on the Pi. The BMI160 uses Pi I²C with its FIFO enabled. The
default launch keeps automatic ROS discovery local to the Pi.

| Component | Source |
| --- | --- |
| ESP32 USB supervisor | [PlatformIO project](ESP32_ROS_Bridge) |
| STM32 UART-only speed controller | [Pinned firmware overlay](foc) |
| Wheel odometry, diagnostics, keyboard, LD06 and BMI160 | [automo_drive](ros2/automo_drive) |
| EKF, mapping, AMCL, Nav2 and coverage planning | [automo_navigation](ros2/automo_navigation) |

Use `pio run -d ESP32_ROS_Bridge` for the ESP32 and `foc/build.sh` for the STM32
after `git submodule update --init`. Building the upstream submodule directly
omits the AutoMo changes. Neither build command flashes hardware.

An autonomous lawn mower built from repurposed parts and hobby components. This project aims to create a fully autonomous ROS-based automatic mower for my parents' backyard.

![CAD Isometric View](Images/cad_isometric.png)

## Project Overview

AutoMo is an attempt to build an automatic lawn mower using mostly parts I have lying around. The project started on 3rd January 2026 and is being developed rapidly in spare time.

### Key Components

- **Drive Motors**: Repurposed hoverboard motors with custom flashed firmware enabling UART-based FOC control and wheel odometry
- **Cutting Motors**: 2x large drone motors as the cutting heads
- **Control Board**: Hoverboard control board with [AutoMo UART firmware](foc/) (based on [hoverboard-firmware-hack-FOC](https://github.com/EmanuelFeru/hoverboard-firmware-hack-FOC))
- **LiDAR**: LD06 360-degree LIDAR module - see my [LD06 interface project](https://github.com/Zando777/LD06)
- **Co-processor**: ESP32 for USB serial, UART and drive supervision
- **Main Computer**: Raspberry Pi 4 8 GB for ROS 2 and autonomous navigation
- **Power**: 2x 18V drill batteries
- **Frame**: 2020 aluminium extrusion with 3D printed mounting brackets

## CAD Design

![Side View](Images/cad_side_view.png)

![Front View](Images/cad_front_view.png)

![Top Isometric](Images/cad_top_isometric.png)

![Rear View](Images/cad_rear_view.png)

## Current Build

### Chassis

![Chassis Overview](Images/chassis_overview.jpg)

The chassis uses 2020 aluminium extrusion as the main frame with hoverboard hub motors for the drive wheels. A caster wheel at the rear provides stability.

![Chassis Top View](Images/chassis_top_view.jpg)

Top view showing the dual drone motors mounted as cutter heads, the hoverboard control board, and wiring to the ESP32.

![Chassis Angle View](Images/chassis_angle_view.jpg)

### Cutter Head Assembly

![Cutter Head](Images/cutter_head.jpg)

3D printed blade guard with drone motor mounted on 2020 extrusion mast.

## Related Projects

- [LD06](https://github.com/Zando777/LD06) - ESP32 interface for LD06 360-degree LIDAR with real-time Python visualisation

## Acknowledgements

- [Emanuel FERU](https://github.com/EmanuelFeru) for the original hoverboard FOC firmware hack which the custom firmware is based on
