# Reproducible checks

From the repository root, install a C++11 compiler, Python 3.12 with PyYAML and
Shapely, and PlatformIO. Use an isolated environment. No physical motors, blades
or sensors are needed for the software checks.

```bash
tests/run.sh
pio run -d ESP32_ROS_Bridge
git submodule update --init
foc/build.sh
```

The native suite checks USB CRC recovery, three historical board layouts, odometry
wrap, encoder discontinuities, LD06 CRC and angular order, weak returns, stationary
gyro calibration, BMI160 register settings, FIFO ordering, stale batches,
serial port settings, polygon clearance and disjoint zones. It then builds the same
ESP bridge and STM32 parser/mixer headers used in the firmware. The loopback fixture
deliberately re-arms between tests. The drive node never does this on its own.

Run the ROS tests in an isolated Jazzy environment with the packages from
[commissioning](commissioning.md). The tests publish synthetic motion demands
in a dedicated local domain. Keep physical controllers and other ROS nodes off
that domain. The following command builds into a temporary directory.

```bash
source /opt/ros/jazzy/setup.bash
tests/jazzy.sh
```

The pseudo-terminal test injects data into the production ROS node and passes its
USB packets through the compiled ESP parser. The sensor check feeds raw scans over a pseudo-terminal, simulates I²C samples and
checks a frozen sensor timeout, FIFO overflow and recalibration after reconnect. The launch check uses fake device
paths, a synthetic map and stationary wheel data to inspect ROS lifecycle states.
The route test drives an ideal kinematic model with the real Nav2 controller, map
server and mission node. It interrupts motion with an obstacle and high pose uncertainty, waits for disarm,
requests a new start, then checks completion of a three-segment route. Ground-truth
pose is injected for this test. It does not measure AMCL accuracy.

This is a software test. It cannot validate the wiring, electrical interface,
motor tuning, outdoor localisation accuracy, control latency on the Pi or stopping distance.

For a longer 50 Hz test, run the following after the native suite. Its optional
argument is duration in seconds. The simulator exchanges one command and one
feedback frame per cycle and updates the command ramp four times per cycle.
Clock inputs are synthetic, starting just before the 32-bit millisecond counter wraps.

```bash
.build/loopback 17100
```

Each block of 1,000 cycles injects one missed host stream, one corrupt feedback
stream, one lost STM32 command stream and one motor inhibit. Verify the expected
count of 3,420 stops over 855,000 cycles. A passing run asserts the expected
command states in software. The motor control ISR and plant are outside this model.

## Commissioning evidence to collect

- Log valid feedback, bad checksums, rejected host requests, command echo, voltage
  and encoder signs. Measure boot and reconnect behaviour for each power-up order.
- Confirm manual disarm and lost communications with the chassis secured. With
  an independent stop available, measure braking and coast-down on the intended surface.
- In the walled garden, run repeated marked routes in shade and full sun. Compare
  physical cross-track error against planned overlap and clearance, including turns.
- Check CPU load, throttling and ROS timing on the actual Pi under sustained load.
  Preserve an exclusion margin for physical stopping and pose error.

## Optional extended ROS tests

For a longer run of the same Jazzy checks, set `AUTOMO_SOAK_SECONDS` to the
desired duration of the serial test or `AUTOMO_FIELD=1` for the larger Nav2
trial. Run these independently in isolated containers to overlap them. Each needs
a separate ROS domain when sharing a network. Set `AUTOMO_TEST_DOMAIN` to
a free test domain if the default domain 114 is already in use.

```bash
AUTOMO_SOAK_SECONDS=15600 tests/jazzy.sh
AUTOMO_FIELD=1 tests/jazzy.sh
```

The serial test alternates lost commands and lost feedback, checking neutral
output and absence of spontaneous re-arm. It reports any additional unexpected
disarms or failed arm attempts. The large trial uses a fictional 24 m by 26 m
lawn with a 4 m square exclusion and a 0.32 m nominal strip spacing. It checks
the estimated centre against the clearance envelope at 40 Hz. The timing is real,
but the model assumes perfect planar velocity tracking and ground-truth pose.

If the large synthetic route is interrupted, the fixture accepts a zero-based
`AUTOMO_TEST_LEG` to position its simulated robot at the beginning of a segment.
It repeats the initial obstacle test and explicit start sequence there. This is
a test fixture option only. Record interrupted runs and resumed segments separately.
