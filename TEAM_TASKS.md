# Phase 2 — Scope & Team Assignments

> **Read this first** (people *and* AI assistants working on this repo).
> This file is the source of truth for who owns what in Phase 2 and for the ROS topic contracts between tasks.

## Professor decisions (confirmed)

- **C++ (`roscpp`) is allowed** alongside C.
- **Standard `gmapping` SLAM is allowed.** We own everything built on top of it.
- Platform stays **ROS 1 Melodic on the host** (user `jetauto`), not the ROS 2 Docker container.

## Scope & owners

| # | Task | Owner | Status |
| :-: | :--- | :--- | :--- |
| 1 | **Human detection + buzzer** — OpenCV spots a person ahead, robot stops and the buzzer sounds. | **Yousef Nader** | Not started |
| 2 | **Ultrasonic for low obstacles** — catches small things on the floor that the LiDAR (mounted higher) misses. | **Aabed** | Code done (PR #2): sensor, robot-level motion block, buzzer/LED/OLED, map memory. HC-SR04 to be wired & tested on robot |
| 5 | **Glass & mirror detection** — LiDAR sees through glass and gets confused by mirrors, ultrasonic doesn't. Mark those spots as walls on the map. | **Refa3y** | Not started |
| 6 | **Relocalization after pickup** *(optional / stretch, hardest)* — pickup detection already exists (IMU); trigger global localization once the robot is put back down. | **Refa3y + Yousef Nader** (best effort) | Optional |

Task numbers follow the original brainstorm list; numbers not listed (3, 4) were dropped.

## Interface contracts (keep these stable)

So the tasks plug together without stepping on each other, every task publishes/consumes these topics:

| Topic | Type | Producer | Consumers |
| :--- | :--- | :--- | :--- |
| `/ultrasonic/range` | `sensor_msgs/Range` (meters, `frame_id: ultrasonic_link`; HC-SR04, ~15° cone, 2 cm–4 m) | #2 `jetauto_ultrasonic` | #5 glass detection, dashboard |
| `/ultrasonic/low_obstacle` | `std_msgs/Bool` (latched-ish, ~20 Hz) | #2 `low_obstacle_guard` | dashboard (blocks forward motion), #1 |
| `/human_detection/detected` | `std_msgs/Bool` | #1 | dashboard / safety |
| `/ros_robot_controller/set_buzzer` | Hiwonder buzzer msg (existing) | #1 (use a **long** beep), #2 (short chirps) | robot board |
| `/safety_gate/state` | `std_msgs/String` `CLEAR`/`FORWARD_BLOCKED`/`STOPPED` | #2 `cmd_vel_safety_gate` | dashboard, anyone |
| *(gate input)* `stop_topics` | list of `std_msgs/Bool` topics in `jetauto_ultrasonic/config/ultrasonic.yaml` | — | #1: add `/human_detection/detected` → robot-level full stop |
| `/virtual_obstacles/add` | `geometry_msgs/PointStamped` (any frame with TF to `map`) | #5 glass/mirror hits | #2 `obstacle_marker` |
| `/map_augmented` | `nav_msgs/OccupancyGrid` = `/map` + virtual obstacles as walls | #2 `obstacle_marker` | dashboard explorer (already), navigation |
| `/global_localization` | `std_srvs/Empty` service (AMCL, existing) | — | #6 calls it after put-down |

Notes for #5: a spot is **glass/mirror** when ultrasonic reads close (`/ultrasonic/range` < ~1 m) but the LiDAR beam in the same direction reads much farther (or max-range / no return). Use the ultrasonic topic from #2 — don't write a second driver. To mark a glass spot as a wall, just publish the point to `/virtual_obstacles/add`; `obstacle_marker` paints it into `/map_augmented` (already shown and used by the dashboard) and **Reset Map** clears it.

Notes for #6: pickup detection is `_on_imu` → `relocated_warning` in `web_dashboard/jetauto_web_server.py`; `trigger_relocalize()` already calls `/global_localization` and spins. What's missing is detecting the *put-down* (IMU back to ~9.8 m/s² on Z and stable for ~1 s) and calling it automatically. Requires AMCL (navigation mode) to be running.

## Working rules (avoid merge conflicts)

1. Put new logic in **your own ROS package** under `ros_packages/<your_package>/` (C++ preferred for safety-critical nodes). Deploy by copying into `~/jetauto_ws/src/` on the robot and running `catkin_make`.
2. `web_dashboard/jetauto_web_server.py` is shared — keep your edits there **small** (subscribe to your topic, gate motion, add a field to `get_state()`), and pull before you edit.
3. One branch per task (`task2-ultrasonic`, `task1-human`, `task5-glass`, `task6-reloc`), merge via PR.
4. Update your row's **Status** in this file when it changes.
