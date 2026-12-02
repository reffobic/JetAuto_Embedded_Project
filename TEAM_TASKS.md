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
| 1 | **Human detection + buzzer** — OpenCV spots a person ahead, robot stops and the buzzer sounds. | **Aabed + Yousef Nader** | In progress (branch `task1-human`) |
| 2 | **Ultrasonic for low obstacles** — catches small things on the floor that the LiDAR (mounted higher) misses. | — | **Cancelled** — overlaps the depth-camera 360° safe border now in `main` |
| 5 | **Glass & mirror detection** — LiDAR sees through glass and gets confused by mirrors, ultrasonic doesn't. Mark those spots as walls on the map. | **Refa3y** | Not started — ⚠️ the plan relied on the ultrasonic (task #2, cancelled); needs another approach, e.g. depth camera vs. LiDAR disagreement |
| 6 | **Relocalization after pickup** *(optional / stretch, hardest)* — pickup detection already exists (IMU); trigger global localization once the robot is put back down. | **reffobic** | Largely done in `main` (Dec 2): pickup pause + scan-to-map auto-relocalize on put-down |

Task numbers follow the original brainstorm list; numbers not listed (3, 4) were dropped.

## Interface contracts (keep these stable)

So the tasks plug together without stepping on each other, every task publishes/consumes these topics:

| Topic | Type | Producer | Consumers |
| :--- | :--- | :--- | :--- |
| `/human_detection/detected` | `std_msgs/Bool` | #1 | dashboard / safety |
| `/ros_robot_controller/set_buzzer` | Hiwonder buzzer msg (existing) | #1 | robot board |
| `/map_glass_overlay` *(suggested)* | `nav_msgs/OccupancyGrid` or merged `/map` | #5 | explorer, navigation |
| `/global_localization` | `std_srvs/Empty` service (AMCL, existing) | — | #6 calls it after put-down |

Notes for #5: with the ultrasonic cancelled, a candidate signal is the **depth camera** reading a close surface where the LiDAR beam in the same direction reads much farther (or no return). Note IR depth can also struggle with glass — test first.

Notes for #6: implemented in `main` by reffobic (Dec 2) inside `jetauto_web_server.py` — pickup freezes the map and motors, and after 1.5 s flat & still it matches the LiDAR scan to the map. Remaining: test it on the robot.

## Working rules (avoid merge conflicts)

1. Put new logic in **your own ROS package** under `ros_packages/<your_package>/` (C++ preferred for safety-critical nodes). Deploy by copying into `~/jetauto_ws/src/` on the robot and running `catkin_make`.
2. `web_dashboard/jetauto_web_server.py` is shared — keep your edits there **small** (subscribe to your topic, gate motion, add a field to `get_state()`), and pull before you edit.
3. One branch per task (`task1-human`, `task5-glass`, `task6-reloc`), merge via PR.
4. Update your row's **Status** in this file when it changes.
