# AutoMo STM32 speed profile

This optional build overlays the pinned GPLv3 hoverboard-robotics source in a
disposable directory. The submodule and its normal PlatformIO build stay unchanged.
Review [the changes](usart.patch) and [the command code](automo.h) together.

```bash
git submodule update --init
foc/build.sh
```

The build is for the pinned **genericSTM32F103RC, USART2** profile only. The local
artifact is `.build/automo-foc/.pio/build/VARIANT_USART/firmware.bin`. Building
does not flash the board. Identify the MCU, board layout, pinout, current shunts,
battery limits and motor orientation, preserve a known working backup and validate
recovery before considering a hardware trial. Never use this image on a different
board by assumption. Run the [diagnostic procedure](../docs/drive.md) first.

## What changes

- The DMA idle callback consumes all available bytes across wrap, assembles split
  commands, handles coalesced commands, rejects bad checksums and drops partial
  frames after a 10 ms gap. A bounded command window excludes the original web
  controller's higher demands.
- Three neutral commands separated by at least 10 ms are required at startup
  and after a 120 ms serial timeout. The main loop takes an atomic snapshot.
  An independent check in the existing 16 kHz control interrupt drops motor enable
  if the main loop heartbeat stops for 800 ticks. This check depends on that
  interrupt continuing to run.
- The original low-pass stage truncates small signed values and mixes via shifts.
  The new profile mixes first and slews each wheel at up to 80 command units/s
  with symmetric rounding. Neutral clears both stored targets immediately.
  This is a speed **request**, not an assurance of standstill or power isolation.
- The existing 22-byte reply carries inhibit and motor-error flags in LED bits
  15 and 14. The ESP32 rejects either. A stock 22-byte image can still supply
  odometry, but lacks these indications and has different timeout behaviour.

The generated inner FOC algorithm, current PI gains, PWM frequency, phase current
limits and thermal/battery protections are unchanged. A command unit corresponds
to nominally one RPM only with the pinned 1000 RPM speed scale and matching input
calibration. EEPROM values may override compiled defaults. Confirm speed at the
wheels. Verify actual acceleration, direction, loaded stopping distance and
temperature with instruments before any field run. There is no hardware validation
of this experimental profile yet.
