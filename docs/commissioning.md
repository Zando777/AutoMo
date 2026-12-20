# From bench to a supervised lawn trial

Use the Pi 4 headless. Run RViz on a second machine on the same trusted ROS network
if required. Keep the physical stop available. Isolate both cutter power feeds
and remove cutting elements throughout this guide. No step enables mowing blades.

## 1. Prepare the Pi and ESP32

Install Ubuntu Server 24.04 **arm64** and [ROS 2 Jazzy ROS Base](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
From this checkout, use Bash on the Pi.

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-smbus python3-shapely python3-yaml \
  ros-jazzy-nav2-bringup ros-jazzy-robot-localization ros-jazzy-slam-toolbox \
  ros-jazzy-tf2-ros ros-jazzy-tf2-ros-py
source /opt/ros/jazzy/setup.bash
cd ros2
colcon build --executor sequential --symlink-install
source install/setup.bash
cd ..
```

Source both setup files in each terminal. The ROS workspace is **ros2/**. Do not
build the entire repository as a ROS workspace.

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

Connect the Pi USB cable to the ESP32. No Wi-Fi configuration is needed. The optional
[STM32 overlay](../foc) can be evaluated separately after baseline measurements.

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
The initial config uses the old standalone sketch's **276 mm** and 165 mm
wheel diameter, plus the ROS driver's 90 ticks/revolution. All need measurement.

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
- Use short I²C wiring and 3.3 V compatible pull-ups for the MPU6050. Check the
  breakout's regulator and pull-ups. Confirm Linux exposes the chosen I²C bus.
  The driver checks WHO_AM_I, sets ±2 g, ±250 degrees/s and a 100 Hz sample
  divider, then estimates bias over 300 stationary samples. Keep the robot still
  until it reports calibration. The EKF fuses gyro yaw rate with wheel velocities.
  AMCL supplies map corrections. A level lift can leave orientation unchanged.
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
