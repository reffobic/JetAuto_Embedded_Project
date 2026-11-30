# `jetauto_ultrasonic` — Task #2: Ultrasonic for low obstacles

The RPLIDAR sits on top of the robot, so it scans a single plane ~15–20 cm above the floor and **misses low things** (shoes, cables, boxes, a fallen bottle). A front-mounted ultrasonic sensor close to the floor catches them; this package turns its readings into a "don't drive forward" flag that the dashboard enforces for teleop and Auto explore.

## Nodes

| Node | What it does |
| :--- | :--- |
| `ultrasonic_driver_node` (C++) | Reads the sensor, publishes `/ultrasonic/range` (`sensor_msgs/Range`, m, REP-117 ±inf). Drivers: **`hcsr04` (default — the sensor we have)** on Jetson GPIO via sysfs, `hiwonder_i2c` (Hiwonder Glowy I2C module, addr `0x77`), `none` (testing). |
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
roslaunch jetauto_ultrasonic ultrasonic.launch            # HC-SR04 (default)
```

Run it alongside `slam.launch` and the web server (see the main README).

### Wiring the HC-SR04 (our sensor)

The JetAuto has **no built-in ultrasonic** (not in any kit's packing list, no topic in our `rostopic list`), so we add our own HC-SR04 to the Jetson Nano's 40-pin header.

| HC-SR04 pin | Jetson Nano header | Notes |
| :--- | :--- | :--- |
| VCC | pin 2 (5 V) | |
| GND | pin 6 (GND) | |
| TRIG | pin 7 (`gpio216`) | 3.3 V output is enough to trigger it |
| ECHO | pin 11 (`gpio50`) **through a divider** | ECHO outputs **5 V**; the Jetson pin is **3.3 V only**. Use 1 kΩ from ECHO to pin 11, and 2 kΩ from pin 11 to GND (→ 3.3 V). Skipping this can damage the Jetson. |

* **Mount:** front-center of the chassis, ~5 cm above the floor, facing straight ahead (not tilted down, or it sees the floor). Update the TF in `launch/ultrasonic.launch` with the real offset.
* **Check the header is free:** the screen/fan may already use some header pins — if pin 7 or 11 is taken, pick other GPIOs and set `trigger_gpio`/`echo_gpio` (sysfs numbers, e.g. pin 12 = `gpio79`, pin 13 = `gpio14`) in `config/ultrasonic.yaml`.
* **Permissions:** `sudo usermod -aG gpio jetauto` (log out/in), or run the node once with sudo to export the pins.
* **Quick wiring check:** `roslaunch jetauto_ultrasonic ultrasonic.launch` then `rostopic echo /ultrasonic/range` and move your hand in front of it. `N consecutive failed reads` = ECHO never goes high → check ECHO wiring/divider and VCC.
* **Limits:** ~2 cm–4 m, ~15° cone. Soft things (fabric, clothes) absorb sound and may read late; thin chair legs at an angle can be missed.

<details><summary>Using the Hiwonder I2C module instead</summary>

`ls /dev/i2c-*`, then `sudo i2cdetect -y -r 1` (try bus 0/8 too) — expect `77`. Set `i2c_device` in the YAML, add the user to the `i2c` group, and launch with `driver:=hiwonder_i2c`.
</details>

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
* Sensor is an **HC-SR04** (confirmed). GPIO pins 7/11 and real-time read accuracy are not yet verified on the robot.
* Mount position in `ultrasonic.launch` TF (`0.15 0 0.05`) is a placeholder.
