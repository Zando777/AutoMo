# AutoMo

> **Development build for supervised rover trials.** Physically isolate both cutter supplies
> and remove cutting elements before commissioning. This software does not control blades,
> detect lift or bumper contact, or replace an independent emergency stop.

[Commission the rover](docs/commissioning.md) · [Diagnose the link](docs/drive.md) · [Test the software](docs/testing.md) · [Validation results](docs/validation.md)

This branch targets a Raspberry Pi 4 with 8 GB, Ubuntu Server 24.04 arm64 and ROS 2 Jazzy.
A USB cable links the Pi to the ESP32. The ESP32 supervises the hoverboard UART.
The LD06 and MPU6050 connect separately to the Pi. No router, socat or ROS 1 driver is required.

| Component | Source |
| --- | --- |
| ESP32 USB supervisor | [PlatformIO project](ESP32_ROS_Bridge) |
| Optional STM32 speed command and UART changes | [Pinned firmware overlay](foc) |
| Wheel odometry, diagnostics, keyboard, LD06 and MPU6050 | [automo_drive](ros2/automo_drive) |
| EKF, mapping, AMCL, Nav2 and coverage planning | [automo_navigation](ros2/automo_navigation) |

The original standalone Wi-Fi controller is retained for history. It has an incompatible
feedback layout and ESC outputs. Do not use it with the wired stack.

An autonomous lawn mower built from repurposed parts and hobby components. This project aims to create a fully autonomous ROS-based automatic mower for my parents' backyard.

![CAD Isometric View](Images/cad_isometric.png)

## Project Overview

AutoMo is an attempt to build an automatic lawn mower using mostly parts I have lying around. The project started on 3rd January 2026 and is being developed rapidly in spare time.

### Key Components

- **Drive Motors**: Repurposed hoverboard motors with custom flashed firmware enabling UART-based FOC control and wheel odometry
- **Cutting Motors**: 2x large drone motors as the cutting heads
- **Control Board**: Hoverboard control board with [custom FOC firmware](hoverboard-firmware-hack-FOC-ROS/) (based on [hoverboard-firmware-hack-FOC](https://github.com/EmanuelFeru/hoverboard-firmware-hack-FOC))
- **LiDAR**: LD06 360-degree LIDAR module - see my [LD06 interface project](https://github.com/Zando777/LD06)
- **Co-processor**: ESP32 for motor control and sensor interfacing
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
