# From bench to a supervised lawn trial

The launch file sets automatic ROS discovery to localhost and clears static
peers for its nodes. Run the command tools on the Pi. For surveying, run RViz
on the Pi with a local or forwarded display. ROS Base alone does not install
RViz. Install `ros-jazzy-rviz2` for the graphical steps.

Keep the physical stop available. Isolate both cutter power feeds and remove
cutting elements throughout this guide. No step enables mowing blades.

## 1. Prepare the Pi and ESP32

Install Ubuntu Server 24.04 **arm64** and [ROS 2 Jazzy ROS Base](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
From this checkout, use Bash on the Pi.

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-smbus python3-shapely python3-yaml \
  ros-jazzy-nav2-bringup ros-jazzy-robot-localization ros-jazzy-slam-toolbox \
  ros-jazzy-tf2-ros ros-jazzy-tf2-ros-py
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
cd ros2
colcon build --executor sequential --symlink-install
source install/setup.bash
cd ..
```

In each new shell at the repository root, source `/opt/ros/jazzy/setup.bash`
and `ros2/install/setup.bash` and repeat the discovery settings. Build only
the **ros2/** directory as a ROS workspace.

First [probe the existing controller](drive.md). If a matching 22-byte stream is
already available, leave the STM32 unchanged for the first test. Build the ESP
project on a computer with PlatformIO. Confirm the target is an **ESP32 DevKit**
with free GPIO16/17 and a USB UART. Check the labels on your module, since some
variants reserve these pins for PSRAM. Disconnect the drive UART while flashing.

```bash
pio run -d ESP32_ROS_Bridge
# Only after identifying the ESP32 serial device
pio run -d ESP32_ROS_Bridge -t upload --upload-port YOUR_ESP_DEVICE
```

Connect the Pi USB cable to the ESP32. The bridge only accepts binary serial
commands. The [AutoMo STM32 build](../foc) uses USART2 exclusively. Validate the
existing link first and confirm your board matches before changing its firmware.

## 2. Configure the chassis

Copy the example config and use persistent USB paths from `ls -l /dev/serial/by-id/`.
Check access to the serial ports and I²C bus as the user running ROS.

```bash
mkdir -p ~/automo
cp ros2/automo_navigation/config/robot.yaml ~/automo/robot.yaml
ros2 launch automo_navigation automo.launch.py robot:=$HOME/automo/robot.yaml
```

This starts disarmed in bench mode. In a second terminal inspect `ros2 topic echo /diagnostics`.
Verify the left and right counts change independently and increase for forward
wheel rotation. The project had conflicting track widths of 276 and 320 mm.
The initial config assumes **276 mm** track, 165 mm wheel diameter and
90 ticks/revolution. All need measurement.

With the wheels clear, verify the command direction, zero and disarm response.

```bash
ros2 run automo_drive jog
```

Use lowercase **e** to request arm at neutral. Wait for ARMED. Tap **w**, **a**,
**s** or **d** to jog. Each keypress expires after 150 ms. **Space** disarms,
**q** quits. A keyboard, network or software watchdog cannot replace a physical
stop. Confirm actual response to disconnects before proceeding. Do not run jog
and an autonomous mission together.

## 3. Check the sensors

- The LD06 needs a **separate** voltage-compatible USB UART on the Pi, 230400 8N1,
  receiving the raw 47-byte packets. The older ESP text visualiser is incompatible.
  Ensure motor power and speed control follow the specific module's documentation.
  The Pi driver only reads data. It does not generate motor PWM.
- Use short I²C wiring and check the breakout regulator and pull-ups for Pi
  compatibility. Confirm Linux exposes the selected bus. In `robot.yaml`, set
  `imu_model: bmi160`, `imu_bus: 1` and `imu_address: 0x68` (or `0x69` as wired).
  The driver requires chip ID `0xd1` at register `0x00` before writing. A breakout
  marking alone cannot identify the sensor. For a confirmed MPU6050 select
  `imu_model: mpu6050` explicitly. There is no automatic fallback.
- Keep the chassis stationary for 500 BMI160 samples (about five seconds). The
  driver configures ±4 g and ±125 degrees/s at 100 Hz, then drains the
  [Bosch FIFO](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi160-ds000.pdf#page=24)
  at 50 Hz. This buffer holds samples in acquisition order between Pi reads.
  Each sample gets an estimated ROS timestamp based on poll time and the 10 ms
  sample spacing. Overflow, a partial read, more than 10 queued samples or a
  sample timeout stops publication and triggers reconnection and recalibration.
  Keep still until the gyro bias is logged again. The MPU6050 option uses 300
  stationary samples and direct register reads.
- The EKF fuses gyro yaw rate with wheel velocities. AMCL supplies map corrections.
  A level lift can leave orientation unchanged.
- Measure laser and IMU translations and rotations in the base frame. Confirm
  front, left, and right in RViz. Check that a counterclockwise turn gives positive
  angular velocity about base Z. Only a near-level, upright laser is accepted for
  a coverage run. Set the swept radius to include the furthest corner and guards.

```bash
ros2 launch automo_navigation automo.launch.py mode:=sensors robot:=$HOME/automo/robot.yaml
ros2 topic hz /scan
ros2 topic hz /imu/data_raw
ros2 topic echo /odometry/filtered --once
```

Run checks in separate terminals. Stop the previous launch before changing mode.
Compare wall returns in full sun and shade at the centre and extreme corners.
Inspect weak sectors and blind areas. The LD06 sees one horizontal plane only.
Confirm a repeatable starting pose, especially in a symmetric rectangular yard.
Only after verifying geometry, set `measured: true` in your copy of robot.yaml.

## 4. Map once

```bash
ros2 launch automo_navigation automo.launch.py mode:=map robot:=$HOME/automo/robot.yaml
# Separate terminals
ros2 run automo_drive jog
ros2 run nav2_map_server map_saver_cli -f ~/automo/yard
```

Drive a slow loop with clear views of adjacent walls. In RViz check map scale,
corners and loop closure before saving. Stop mapping. Start localisation and set
the initial pose on the saved map using RViz's **2D Pose Estimate**. Use a known
physical starting position and heading. Drive a short test and compare actual
positions against the map. A confident AMCL estimate can still be wrong.

```bash
ros2 launch automo_navigation automo.launch.py mode:=localize \
  robot:=$HOME/automo/robot.yaml map:=$HOME/automo/yard.yaml
```

## 5. Draw and preview the route

While localised and disarmed, run the survey helper in a separate terminal.
Substitute your measured swept radius and field-tested margins for the examples.

```bash
ros2 run automo_navigation survey --ros-args -p output:=$HOME/automo/garden.yaml \
  -p body_radius:=0.40 -p clearance:=0.30 -p lane_spacing:=0.32 -p angle_deg:=0.0
```

In RViz set **Fixed Frame** to **map**. Add the saved Map, a MarkerArray on
`/survey/rings` and a Path on `/survey/preview`. Use transient local durability
for the last two displays. Use **Publish Point** on `/clicked_point` for each
perimeter corner in sequence. The helper closes each polygon. For each garden
bed, call the exclusion service once, then click its corners. Undo removes the
last vertex or an empty ring. Call preview after edits. Inspect all strips and
connectors against the map before saving. Save refuses to overwrite existing files.

```bash
ros2 service call /survey/exclude std_srvs/srv/Trigger '{}'
ros2 service call /survey/undo std_srvs/srv/Trigger '{}'
ros2 service call /survey/preview_route std_srvs/srv/Trigger '{}'
ros2 service call /survey/save std_srvs/srv/Trigger '{}'
```

For manual YAML entry, see [garden.yaml](../ros2/automo_navigation/examples/garden.yaml).
Record the lawn vertices in **map-frame metres**, in order around the perimeter.
Add separate polygons for trees, beds, paving, water and other exclusions. The
software never detects grass. The route planner cannot infer the boundaries
from the occupancy grid. The garden file must be surveyed against this exact map.

```bash
ros2 run automo_navigation plan ~/automo/garden.yaml --output ~/automo/preview.json
```

Use the measured swept radius in both files. Choose clearance from braking,
localisation and tracking tests with a margin. Pick lane spacing below measured
cutting width by enough to tolerate errors on adjacent passes. The planner offsets
the perimeter and exclusions, clips parallel lines and routes between them within
the inset. Narrow passages may need separate zones. Leave space for a perimeter
strip that may require manual trimming. The route is geometric, with no dynamic
rerouting, docking or automatic resume.

## 6. Supervised blade-free coverage

Replace all fictional coordinates and remove the example flag only on your
surveyed copy. Position the axle midpoint within 8 cm of the preview's first
point, with a clear turning circle. Stop any manual drive launch first.

```bash
ros2 launch automo_navigation automo.launch.py mode:=coverage \
  robot:=$HOME/automo/robot.yaml map:=$HOME/automo/yard.yaml garden:=$HOME/automo/garden.yaml
```

Initialise AMCL again. Inspect the full transient-local `/coverage_path` in RViz.
Verify the path, robot pose, costmap, stopping margins, fresh scan and clear area
before deliberately starting. No trajectory runs on launch.

```bash
ros2 service call /mission/start std_srvs/srv/Trigger '{}'
ros2 service call /mission/stop std_srvs/srv/Trigger '{}'
```

Use the second command to request a software stop. A fault cancels tracking and
requests disarm. Reposition at the indicated segment start before a deliberate
restart. The segment index is in RAM. Restarting the node resets the route.

**Before considering powered cutters**, engineer a verified independent stop and
restart interlock, guard/containment, lift detection and contact protection. A
bumper can use a sprung outer rail with monitored switches. A lift switch can
sense a suspended wheel unloading or body movement relative to the chassis.
Neither is present here. Validate stopping time and hazard coverage separately.
Consult [IEC 60335-2-107](https://webstore.iec.ch/en/publication/29806) and
requirements applicable to the machine. This project makes no safety certification claim.
