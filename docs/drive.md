# Trace the drive link

Disconnect both cutting systems and secure the chassis with wheels clear. Keep a physical
means of stopping power within reach. Stop all command publishers and serial monitors
before probing. Opening USB can reset the ESP32. Probe only on an isolated,
stationary bench.

## One wired drive path

| Connection | Transport | Expected packets |
| --- | --- | --- |
| Pi to ESP32 USB UART | 115200 8N1 | 13-byte requests and 38-byte status with CRC |
| ESP32 GPIO17 TX → STM32 PA3 RX | 115200 8N1 | 8-byte commands |
| ESP32 GPIO16 RX ← STM32 PA2 TX | 115200 8N1 | 22-byte feedback including wheel counts |

The pin names follow the pinned STM32F103RC target. Compare the
[original connector reference](../Images/hoverboard_pinout.png) with your actual
PCB. A different revision or firmware can move the port. The Pi drive node
expects the ESP32 protocol. It cannot drive a raw hoverboard UART directly.

The original ESP sketch expected 18-byte feedback. Other builds add two current
fields for 26 bytes. Receiving bytes alone does not prove the layout matches.
The probe recognises all three lengths for diagnosis. Motion requires 22 bytes.
The stock STM32 parser also expected one complete command per idle interrupt.
The [AutoMo build](../foc) handles fragmented and adjacent frames. These are
possible causes of the earlier failure. The previous wiring and image are unknown.

## Listen first

From the repository root, pick one source. These commands send no motor commands.

```bash
python3 tools/probe.py --file capture.bin
python3 tools/probe.py --port /dev/serial/by-id/YOUR_ADAPTER --seconds 10
```

For raw UART capture, use a voltage-compatible adapter with RX and ground only.
Disconnect all other transmitters first. Check voltage and pinout on your exact board
before wiring. The hoverboard connector may expose battery voltage. Never connect
its power pin to logic power. Use a suitable isolated interface where required.

The probe checks repeated adjacent markers and XOR words. The XOR is weak, so the
inferred size is a diagnostic clue. On the ESP32 USB port the probe decodes
the outer status frames instead. Status with no good packets isolates
the fault to the ESP32-to-STM32 side. Only the 22-byte layout is supported for motion.

## Check one hop at a time

1. Verify the 115200 8N1 TX stream at the STM32. The pinned image uses the USART2
   sensor port, often labelled left. Verify connector orientation and PCB revision.
   Check that its supply stays stable before and during startup.
2. Check the same bytes at ESP32 GPIO16 (RX). GPIO17 (TX) goes to STM32 RX.
   Use a short twisted pair for each signal with a ground return, keep clear of
   phase wires and ESCs, and confirm a common reference for non-isolated UART.
3. Check the Pi USB device by persistent ID, permissions and ownership. Avoid hubs
   during diagnosis. A charge-only cable, another process holding the port or a
   rebooting ESP can look like a dead UART. Check kernel messages for USB resets.
4. Verify battery reading against a meter. With motor power isolated and the board
   able to report, hand-turn one wheel at a time and check count sign and scale.
   Only proceed to powered, secured wheel tests after these checks.
5. Log idle and loaded runs separately. If errors only appear under torque,
   investigate supply dips, ground bounce and coupling before changing controller gains.

```bash
ls -l /dev/serial/by-id/
journalctl -kf
ros2 topic echo /diagnostics
ros2 topic hz /wheel/odom
ros2 bag record /diagnostics /wheel/odom /cmd_vel /imu/data_raw /scan
```

| Observation | Next check |
| --- | --- |
| USB open, no valid status for four seconds | USB cable, correct ESP image, serial monitor, boot loops |
| Good frames stay at zero, bad frames climb | Wrong frame size or corrupted STM32 UART |
| Good and bad both unchanged | Missing TX signal, port selection, baud or board power |
| Echo timeout while feedback is healthy | ESP TX to STM32 RX, wrong input mode or image |
| Board inhibited | Check for motor fault, missing neutral qualification, invalid stored limits or serial timeout |
| ESP sequence discontinuity | Look for a reset, lost USB reports or a stalled host |
| Only odometry scale or direction is wrong | Confirm 90 Hall transitions per revolution, wheel diameter, track and signs |

The drive diagnostic retains the most recent disarm reason, disarm count and
two peak gaps from that armed interval. A large `last_disarm_poll_ms` shows the
Pi did not service the serial callback on time. A large `last_disarm_status_ms`
with a normal poll gap points instead to missing USB status frames. The status gap
includes the host scheduling delay. These numbers help distinguish a stalled ROS
executor from a lost device. They do not diagnose electrical faults directly.

## Wire contract

USB and UART both use 115200 8N1. The host answers at most once per 50 Hz report.
All integer fields are little endian. The USB CRC is CRC-16/CCITT-FALSE over preceding bytes.

| Direction | Size | Layout in order |
| --- | --- | --- |
| STM32 to ESP | 22 | 0xabcd, steer, speed, rpm R/L, ticks R/L, battery cV, temperature deci-C, LED flags, XOR. All words are 16-bit. |
| ESP to STM32 | 8 | 0xabcd, signed steer, signed speed, XOR |
| ESP to Pi | 38 | S1, token u32, flags u8, fault u8, good/bad/rejected u16 each, feedback snapshot, CRC u16 |
| Pi to ESP | 13 | C1, echoed token u32, mode u8, steer i16, speed i16, CRC u16 |

The token increments at 50 Hz. Old, duplicate and out-of-window replies are rejected.
Flags 1 and 2 indicate fresh feedback and armed. Modes 0, 1 and 2 mean stop,
arm at zero and drive. Counters wrap at 65536. The token and CRC are transport
checks. Local ROS discovery is a convenience, not access control. Keep the
Pi isolated and allow only one command source.

| Condition | Software response |
| --- | --- |
| USB reports missing for 120 ms | Pi drops the arm state and resets encoder baseline |
| No fresh stamped demand for 200 ms | Pi requests disarm and zero. Source stamps older than 150 ms are rejected. |
| No accepted host packet for 150 ms | ESP32 disarms and sends zero at the next 20 ms tick |
| No valid feedback for 100 ms or inhibit flag | ESP32 disarms |
| Echo not matching for 200 ms | ESP32 disarms. A zero echo alone cannot prove the TX path works. |
| ESP32 silent | AutoMo STM32 inhibits drive after 120 ms. Stock firmware can take much longer. |

These are software thresholds, not measured stopping distances. A broken command wire
prevents zero from reaching the STM32. Zero speed can still produce holding torque.
Independent traction and cutter shutdown remain essential.
