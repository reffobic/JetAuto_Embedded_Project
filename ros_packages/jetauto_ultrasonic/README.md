# `jetauto_ultrasonic` — Task #2: Ultrasonic for low obstacles

The RPLIDAR sits on top of the robot, so it scans a single plane ~15–20 cm above the floor and **misses low things** (shoes, cables, boxes, a fallen bottle). A front-mounted ultrasonic sensor close to the floor catches them; this package turns its readings into a "don't drive forward" flag that the dashboard enforces for teleop and Auto explore.

## Nodes

| Node | What it does |
| :--- | :--- |
| `ultrasonic_driver_node` (C++) | Reads the sensor, publishes `/ultrasonic/range` (`sensor_msgs/Range`, m, REP-117 ±inf). Drivers: `hiwonder_i2c` (Hiwonder Glowy I2C module, addr `0x77`), `hcsr04` (HC-SR04 on Jetson GPIO via sysfs), `none` (testing). |
| `low_obstacle_guard_node` (C++) | Median filter (5 samples) + hysteresis (block < 0.25 m, release > 0.35 m, 2-sample confirm). Publishes `/ultrasonic/low_obstacle` (Bool), `/ultrasonic/filtered_range` (Float32), `/ultrasonic/lidar_missed` (Bool: ultrasonic blocked but LiDAR front clear), `/ultrasonic/sensor_ok` (Bool). |

Dashboard integration (`web_dashboard/jetauto_web_server.py`): while `/ultrasonic/low_obstacle` is true (and fresh), any **forward** velocity is zeroed — reverse, strafe and rotation still work. In Auto mode the explorer treats it as a 0.30 m front obstacle, so it backs off and turns using the existing corner-escape logic. A **SONAR** pill in the header shows the distance and `BLOCK`.

Task #5 (glass/mirror): use `/ultrasonic/range` or `/ultrasonic/filtered_range`; `/ultrasonic/lidar_missed` is already the "ultrasonic sees something the LiDAR doesn't" signal at short range.

## Build & run on the JetAuto

```bash
# from your laptop
scp -r ros_packages/jetauto_ultrasonic jetauto@192.168.149.1:~/jetauto_ws/src/
scp -r web_dashboard jetauto@192.168.149.1:~/
# on the robot
cd ~/jetauto_ws && catkin_make --pkg jetauto_ultrasonic && source devel/setup.bash
roslaunch jetauto_ultrasonic ultrasonic.launch            # Hiwonder I2C module
roslaunch jetauto_ultrasonic ultrasonic.launch driver:=hcsr04
```

Run it alongside `slam.launch` and the web server (see the main README).

### Find the sensor first
* **I2C module:** `ls /dev/i2c-*` then `sudo i2cdetect -y -r 1` (try bus 0/8 too) — expect `77`. Set `i2c_device` in `config/ultrasonic.yaml`. User needs the `i2c` group (`sudo usermod -aG i2c jetauto`).
* **HC-SR04:** VCC 5 V, GND, TRIG → header pin 7 (`gpio216`), ECHO → **voltage divider (5 V → 3.3 V)** → pin 11 (`gpio50`). Pin numbers are Jetson Nano; adjust `trigger_gpio`/`echo_gpio`. User needs the `gpio` group or run once with sudo.

### Test without hardware
```bash
roslaunch jetauto_ultrasonic ultrasonic.launch driver:=none
rostopic pub -r 15 /ultrasonic/range sensor_msgs/Range '{range: 0.15, min_range: 0.02, max_range: 4.0}'
rostopic echo /ultrasonic/low_obstacle      # -> true; W in the dashboard no longer moves forward
```

### Unit tests
```bash
catkin_make run_tests_jetauto_ultrasonic
```

## Tuning (`config/ultrasonic.yaml`)
* `stop_distance` / `clear_distance` — raise if the robot still bumps things at full speed (0.4 m/s needs ~0.25 m to stop).
* `block_on_stale: true` — fail-safe: no forward motion if the sensor goes silent (default off so a missing sensor doesn't brick the robot).
* `lidar_front_angle` — if the LiDAR frame is rotated vs. the robot front (check `/scan` in RViz), set this so `lidar_missed` looks at the right beams.

## Status / not yet verified on hardware
* Which ultrasonic module our kit has is **not confirmed yet** — check the kit, then pick the driver.
* Mount position in `ultrasonic.launch` TF (`0.15 0 0.05`) is a placeholder.
