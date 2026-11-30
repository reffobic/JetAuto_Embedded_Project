# `jetauto_ultrasonic` — Task #2: Ultrasonic for low obstacles

The RPLIDAR sits on top of the robot, so it scans a single plane ~15–20 cm above the floor and **misses low things** (shoes, cables, boxes, a fallen bottle). A front-mounted ultrasonic sensor close to the floor catches them; this package turns its readings into a "don't drive forward" flag that the dashboard enforces for teleop and Auto explore.

## What happens when it sees something

| Situation | Robot behaviour |
| :--- | :--- |
| Something low appears < 25 cm ahead | Forward motion is blocked for **every** motion source (dashboard, PS2 pad, keyboard teleop, move_base). Reverse, strafe and turning still work. One short **chirp**, status **LED blinks**, OLED shows **LOW OBSTACLE**. The spot is **remembered on the map**. |
| Someone keeps driving forward into it | Command is cancelled; **double beep** (max once per 1.2 s). |
| Auto explore runs into it | Explorer backs off and turns (existing corner-escape logic), and won't pick a frontier through the remembered spot. |
| Object removed (> 35 cm) | Forward motion allowed again, OLED shows **PATH CLEAR**. The mark stays on the map until it's not re-seen for 10 min, or **Reset Map**. |

## Nodes (`roslaunch jetauto_ultrasonic ultrasonic.launch` starts all of them)

```
HC-SR04 --> ultrasonic_driver --/ultrasonic/range--> low_obstacle_guard --/ultrasonic/low_obstacle--+--> cmd_vel_safety_gate  (blocks motion)
                                                                                                    +--> obstacle_feedback     (buzzer/LED/OLED)
                                                                                                    +--> obstacle_marker       (/map_augmented)
                                                                                                    +--> web dashboard         (SONAR pill, own gating)
```

| Node | What it does |
| :--- | :--- |
| `ultrasonic_driver_node` (C++) | Reads the sensor, publishes `/ultrasonic/range` (`sensor_msgs/Range`, m, REP-117 ±inf). Drivers: **`hcsr04` (default — the sensor we have)** on Jetson GPIO via sysfs, `hiwonder_i2c`, `none` (testing). |
| `low_obstacle_guard_node` (C++) | Median filter (5 samples) + hysteresis (block < 0.25 m, release > 0.35 m, 2-sample confirm). Publishes `/ultrasonic/low_obstacle` (Bool), `/ultrasonic/filtered_range` (Float32), `/ultrasonic/lidar_missed` (Bool: ultrasonic blocked but LiDAR front clear), `/ultrasonic/sensor_ok` (Bool). |
| `cmd_vel_safety_gate_node` (C++) | **Robot-level safety layer.** Applies the block to every motion command, not just the dashboard's. `forward_block_topics` → no `vx > 0`; `stop_topics` → full stop (task #1 can plug `/human_detection/detected` in here). Publishes `/safety_gate/state` (`CLEAR`/`FORWARD_BLOCKED`/`STOPPED`) and `/safety_gate/intervened`. Two modes, see below. |
| `obstacle_feedback_node.py` | Buzzer / LED / OLED via `/ros_robot_controller/set_buzzer`, `set_led`, `set_oled`. Message types are read from the running Hiwonder controller at startup and fields are filled by name, so nothing is compiled against Hiwonder packages. **Check the startup log line** `feedback: /ros_robot_controller/set_buzzer -> <type> fields=[...]` on the real robot. |
| `obstacle_marker_node` (C++) | Turns blocked + distance into a map-frame point (via TF `ultrasonic_link`) and publishes **`/map_augmented`** = `/map` + remembered obstacles (as walls). Also accepts points on **`/virtual_obstacles/add`** (`geometry_msgs/PointStamped`) — **task #5 should publish glass/mirror hits here**. `/virtual_obstacles/clear` service forgets them. |

Dashboard integration (`web_dashboard/jetauto_web_server.py`): uses `/map_augmented` instead of `/map` while it's being published (shown/explored as walls), calls `/virtual_obstacles/clear` on **Reset Map**, zeroes forward velocity while blocked (works even without the gate node) and shows a **SONAR** pill in the header.

### Safety gate modes
* **`override` (default — no Hiwonder files changed).** The gate watches `/jetauto_controller/cmd_vel` and `/cmd_vel`. When another node sends a forbidden command, the gate immediately re-publishes the corrected one on the same topic, so the chassis driver's latest command is the safe one. When the gate engages it also re-sends the corrected *last* command, because keyboard teleop sends one message per key press. Limitation: the forbidden command reaches the driver for ~1 ms before the correction.
* **`mux` (strict, optional).** Nothing unsafe ever reaches the motors: every motion source publishes to `/jetauto_controller/cmd_vel_unsafe` and only the gate publishes to `/jetauto_controller/cmd_vel`. That needs a `<remap from="/jetauto_controller/cmd_vel" to="/jetauto_controller/cmd_vel_unsafe"/>` in each Hiwonder launch file that publishes motion (find them with `rostopic info /jetauto_controller/cmd_vel` → *Publishers*) and the same change in the dashboard. Only worth doing after `override` mode works on the robot.

### Who uses what (other tasks)
* **#1 human detection:** add your Bool topic to `stop_topics` in `config/ultrasonic.yaml` to get a full stop for free; use a **long** beep so people can tell the alerts apart (ours are short chirps).
* **#5 glass/mirror:** read `/ultrasonic/range`; publish detected glass points to `/virtual_obstacles/add` and they appear as walls on `/map_augmented` (which the dashboard explorer already uses).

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

* **Mount:** front-center of the chassis, facing straight ahead or tilted **slightly up**. Height is a trade-off: the HC-SR04 cone is ~15° wide, so at 5 cm the cone edge hits the floor ~20 cm ahead and smooth floors can echo back as a fake obstacle; at ~8–10 cm it's usually clean but very flat objects (< 3 cm) are missed. Start at **~8 cm** and run the floor-echo test below. Then put the real offset in the TF line of `launch/ultrasonic.launch`.
* **Floor-echo test:** with nothing in front, on the lab floor, `rostopic echo /ultrasonic/range` should read > 1 m (or `inf`) steadily. If it reads ~0.2–0.5 m with nothing there, it's seeing the floor — raise or tilt it up.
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
* Mount position in `ultrasonic.launch` TF (`0.15 0 0.08`) is a placeholder.
* Hiwonder buzzer/LED/OLED message types and field names are discovered at runtime; verified against stand-in messages with fields `freq/on_time/off_time/repeat`, `id/on_time/off_time/repeat`, `index/text` — confirm on the robot (`rosmsg show ros_robot_controller/BuzzerState`). Which `led_id` / `oled_line` is free is unknown.
* Safety gate tested in `override` mode only (in a ROS Melodic container with fake inputs). Check on the robot that the chassis actually stops when teleop drives at an obstacle.
