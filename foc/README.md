# AutoMo STM32 UART firmware

Use this build for the **genericSTM32F103RC** target. The only motor command
input is USART2 at **115200 8N1**. The ESP32 sends 8-byte speed and steering
commands and receives 22-byte feedback with encoder counts. See the
[pin mapping, diagnostics and protocol](../docs/drive.md).

```bash
git submodule update --init
foc/build.sh
```

The script extracts the pinned GPLv3 upstream source into a fresh directory,
applies [the firmware changes](usart.patch) and builds [one PlatformIO
environment](automo_uart.ini). The [configuration check](uart_profile.h) rejects
extra control inputs. A [post-link check](check_image.py) inspects the compiled
symbols for the required UART receiver and forbidden alternatives. Output files
are `.build/automo-uart/firmware.bin` and `.build/automo-uart/firmware.elf`.
Building the upstream submodule directly omits these changes.

**No hardware has been flashed or validated.** Confirm MCU, connector layout,
current shunts, battery, motor orientation and a recovery procedure first.
Back up the existing flash and settings. The pinned configuration assumes a
10-cell series pack. Its temperature alarm and temperature shutdown are disabled
pending calibration. Do not rely on temperature telemetry for protection.

## Control behaviour

- USART3 debug commands, sideboard control, RC inputs, analogue throttle,
  joystick scaling and button calibration menus are excluded. The power button
  disables drive on detection and requests shutdown after an 80 ms hold.
- The [receiver](automo.h) handles fragmented and adjacent packets across
  DMA wrap. It checks the marker, XOR and range, and discards partial frames
  after a 10 ms gap. Only receive idle events drain the buffer. TX completion
  shares that interrupt and no longer triggers a receive data register read.
- Startup and recovery after 120 ms without a valid packet require three
  neutral commands at least 10 ms apart. A separate 16 kHz control interrupt
  drops motor enable after 800 ticks without a main-loop heartbeat. This
  depends on the interrupt continuing to run.
- The mixer limits each wheel to ±45 command units and slews at up to
  80 units/s with symmetric rounding. Neutral clears both targets immediately.
  Zero speed can still produce holding torque. Use independent power isolation.
- Nonzero enabled wheel requests reset the 30-minute idle shutdown timer.
  Neutral packets alone do not keep the board awake. The upstream threshold
  above 50 units was unreachable at AutoMo speeds.
- The feedback LED word carries drive inhibit in bit 15 and motor error in
  bit 14. The ESP32 disarms on either. A stock 22-byte image can supply
  odometry but lacks these indications and has different timeout behaviour.
- The generated inner FOC algorithm, current PI gains, PWM frequency and
  compiled motor limits are unchanged. Valid saved current and speed limits
  can lower the compiled ceilings. Missing, zero or excessive values under a
  matching settings key inhibit drive. Without a matching key, compiled limits
  apply. The firmware ignores stored joystick offsets.

Measure actual wheel speed, direction, acceleration, loaded stopping distance
and temperature in secured, blade-free trials. One command unit corresponds to
nominally one RPM only with the pinned 1000 RPM speed scale.
