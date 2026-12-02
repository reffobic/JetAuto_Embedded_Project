# JetAuto Embedded Systems Project — Autonomous SLAM & Live Mission Control

An embedded Linux / ROS robotics project built on the **Hiwonder JetAuto** platform. Instead of relying on Hiwonder's pre-packaged phone app demos, this project owns the **autonomous exploration**, **safety overrides**, **hardware telemetry**, and **real-time web visualization** layers.

### Example SLAM Map — Department Hallway & Embedded Systems Lab
*Captured live by our JetAuto using Gmapping + RPLIDAR A1 (`0.05 m/pixel` resolution). Raw ROS map files: [`maps/department_hallway_and_lab.pgm`](maps/department_hallway_and_lab.pgm) & [`maps/department_hallway_and_lab.yaml`](maps/department_hallway_and_lab.yaml).*

![Department Hallway and Embedded Systems Lab SLAM Map](maps/department_hallway_and_lab.png)

---

## Table of Contents
1. [Hardware & Dual-ROS System Profile](#1-hardware--dual-ros-system-profile)
2. [How to Connect (No USB Drive Needed)](#2-how-to-connect-no-usb-drive-needed)
3. [Live Web Dashboard (`web_dashboard/`)](#3-live-web-dashboard-web_dashboard)
4. [Step-by-Step: Deploy, Run & Stop Cleanly](#4-step-by-step-deploy-run--stop-cleanly)
5. [How to Save & Download the Map to Your Laptop](#5-how-to-save--download-the-map-to-your-laptop)
6. [Desktop Shortcuts & Verified ROS 1 Topics](#6-desktop-shortcuts--verified-ros-1-topics)
7. [Issues Encountered & How We Solved Them](#7-issues-encountered--how-we-solved-them)
8. [Phase 2 Roadmap (What To Do Next)](#8-phase-2-roadmap-what-to-do-next) — see also [`TEAM_TASKS.md`](TEAM_TASKS.md)

---

## 1. Hardware & Dual-ROS System Profile

| Component | Verified Details |
| :--- | :--- |
| **Platform** | Hiwonder JetAuto (Mecanum chassis + expansion board with IMU, encoders, OLED, buzzer, LEDs) |
| **Host OS (Native)** | Ubuntu 18.04, **ROS 1 Melodic** (`1.14.13`), Image `\|V2.0.2\|App1.0\|2024-10-19\|` |
| **Docker Container** | Container `jetauto` (`ros:humble`), **ROS 2 Humble**, Image `\|V1.0.1\|2024-10-21\|` |
| **LiDAR** | RPLIDAR **A1M8** (Firmware `1.29`, Boost mode, 10 Hz, 12 m max range) |
| **Depth Camera** | Orbbec **Astra Pro Plus** (USB ID `2bc5:050f`) |
| **Audio / TTS Tools** | `/usr/bin/espeak`, `/usr/bin/spd-say`, `/usr/bin/aplay` |
| **Wi-Fi Hotspot (AP Mode)** | SSID: `HW-XXXX` / Password: `hiwonder` |
| **Jetson IP Address** | `192.168.149.1` (`172.17.0.1` is Docker bridge) |
| **Host SSH / NoMachine** | Username: `jetauto` / Password: `hiwonder` |
| **ROS 2 Docker User** | Username: `ubuntu` (inside container `jetauto`) |

> **Important Note for Teammates (`jetauto` vs `ubuntu`):**
> On this JetAuto, the **host OS** runs **Ubuntu 18.04 + ROS 1 Melodic** as user **`jetauto`** (password `hiwonder`), and all desktop shortcuts run ROS 1 from `~/jetauto_ws`. The terminal icon on the Jetson's 7-inch screen opens inside the **ROS 2 Humble Docker container** as user **`ubuntu`**. SSH and NoMachine connect to the **host OS**, so always log in with **`jetauto` / `hiwonder`**.

---

## 2. How to Connect (No USB Drive Needed)

1. **Join the JetAuto Wi-Fi Hotspot:**
   Connect your laptop to the robot's `HW-XXXX` Wi-Fi network (password: `hiwonder`).
2. **SSH from Terminal (Mac/Linux/Windows):**
   ```bash
   ssh jetauto@192.168.149.1
   # Password: hiwonder
   ```
3. **Remote Coding (Antigravity / VS Code Remote-SSH):**
   - Press `Cmd + Shift + P` (or `Ctrl + Shift + P`) → **Remote-SSH: Connect to Host** → `jetauto@192.168.149.1`.
   - Open `/home/jetauto/jetauto_ws`.
4. **NoMachine (Optional — for viewing RViz on the Jetson desktop):**
   - Download the free **NoMachine** client.
   - Add connection: Host `192.168.149.1`, Port `4000`, Protocol `NX`, login `jetauto` / `hiwonder`.
   - *Tip:* Under **Configuration → Multimedia**, **uncheck** `Use UDP communication for multimedia data` if it disconnects, and run `sudo /usr/NX/bin/nxserver --restart` over SSH.
   - *(You don't need NoMachine when using our Web Dashboard below!)*
5. **Entering the ROS 2 Humble Docker Container (Optional):**
   ```bash
   docker exec -it -u ubuntu jetauto zsh
   ```

---

## 3. Live Web Dashboard (`web_dashboard/`)

Our custom **JetAuto Mission Control** dashboard runs **100% offline** on the JetAuto hotspot with **zero external pip/npm dependencies** (works natively on Ubuntu 18.04 / ROS 1 Melodic / Python 2.7 & 3):

* [`web_dashboard/jetauto_web_server.py`](web_dashboard/jetauto_web_server.py) — Multi-threaded HTTP + ROS 1 bridge.
* [`web_dashboard/index.html`](web_dashboard/index.html) — Dark-mode Mission Control web UI.

### Features Included (Phase 1)
* **Live 2D OccupancyGrid Map (`/map`):** Pan (drag), zoom (scroll), and Follow Robot toggle on an HTML5 `<canvas>`.
* **Live LiDAR Overlay (`/scan`):** Real-time laser points and toggleable laser rays transformed into the `/map` frame via TF.
* **Live Camera Stream (`/api/camera.mjpg`):** Smooth MJPEG video from `/depth_cam/color/image_raw` with automatic fallback to the Astra Pro Plus UVC stream (`/dev/video*`).
* **Standalone Autonomous Frontier Explorer (**`Start Auto` / `Stop Auto`**):**
  * Scans `/map` for genuine open unexplored frontiers (ignores corners/wall shadows within 35 cm of mapped walls).
  * Uses **committed corner-escape hysteresis** (when front distance `< 0.55 m`, locks one turn direction until front is clear `>= 0.80 m` so it never oscillates left-right in corners).
  * Automatically stops when no open frontiers remain.
* **Full 3-DOF Mecanum Teleop:** `W`/`S` (forward/back), `A`/`D` (turn), `Q`/`E` (strafe left/right), on-screen touch/mouse buttons, and linear/angular speed sliders.
* **Safety Controls:**
  * **0.6s Deadman Watchdog:** Automatically stops the motors if Wi-Fi drops or the browser tab closes.
  * **Latched E-STOP (`Space`):** Immediately cancels navigation goals and locks motors at `0 m/s` at 20 Hz until reset.
* **Map & Localization Tools:** **Reset Map** (deletes old map and restarts `slam_gmapping` fresh), **Save Map** (`~/my_map.pgm` & `.yaml`), **IMU Pickup Warning**, plus **Set Pose (`/initialpose`)** and **Auto Re-localize (`/global_localization`)** for AMCL Navigation mode.

---

## 4. Step-by-Step: Deploy, Run & Stop Cleanly

### Step 1 — Copy `web_dashboard` to the JetAuto (Local Laptop Terminal)
```bash
scp -r ./web_dashboard jetauto@192.168.149.1:~/
# Password: hiwonder
```

### Step 2 — Stop Background App & Start SLAM (SSH Terminal 1)
```bash
sudo systemctl stop start_app_node
roslaunch jetauto_slam slam.launch robot_name:=/ master_name:=/
```
Wait ~10 seconds until `RPLidar health status : OK.`, `Gyro calibration complete!`, and `Registering First Scan` appear.

### Step 3 — Start the Web Dashboard Server (SSH Terminal 2)
```bash
python ~/web_dashboard/jetauto_web_server.py
```

### Step 4 — Open on Your Laptop Browser
Open Chrome or Safari and go to:
**http://192.168.149.1:8080**

* Put the JetAuto on the floor with room to move.
* Click **Start Auto** to let it autonomously explore and map the room, or drive manually with **`W/A/S/D` + `Q/E`**.
* Press **`Space`** or click **E-STOP** anytime for an instant stop.
* Click **Reset Map** anytime to wipe the map and start a fresh scan.

### Step 5 — Stop Everything Cleanly
1. Click **Save Map** in the dashboard first (if you want to keep the map).
2. Press **`Ctrl+C`** in SSH Terminal 2 (stops web server & sends motor stop).
3. Press **`Ctrl+C`** in SSH Terminal 1 and wait 3–5 seconds for LiDAR and SLAM nodes to shut down.
4. *(Optional)* Re-enable Hiwonder's default phone app: `sudo systemctl start start_app_node`.

---

## 5. How to Save & Download the Map to Your Laptop

1. **Save the map on the JetAuto:**
   Either click the **Save Map** button in the web dashboard, or run in an SSH terminal while SLAM is running:
   ```bash
   rosrun map_server map_saver -f ~/my_map
   ```
   This saves two files on the Jetson: `/home/jetauto/my_map.pgm` (the map image) and `/home/jetauto/my_map.yaml` (resolution & origin metadata).

2. **Download both files to your Mac/Laptop (run in a local terminal, NOT inside SSH):**
   ```bash
   scp jetauto@192.168.149.1:~/my_map.pgm jetauto@192.168.149.1:~/my_map.yaml ~/Desktop/
   ```
3. **Open the map on Mac:**
   ```bash
   open ~/Desktop/my_map.pgm
   ```
   * **White** = open floor space
   * **Black** = walls / obstacles
   * **Gray** = unexplored space

---

## 6. Desktop Shortcuts & Verified ROS 1 Topics

### Desktop Shortcuts Audited (`~/Desktop/*.desktop`)
| Shortcut | Script Path | Purpose |
| :--- | :--- | :--- |
| **SLAM** | `~/jetauto_ws/src/jetauto_bringup/scripts/slam.sh` | Stops `start_app_node`, runs `jetauto_slam/slam.launch` (Gmapping) + RViz + teleop + `map_save.py`. |
| **SLAM Automatic** | `~/jetauto_ws/src/jetauto_bringup/scripts/slam_automatic.sh` | Runs `jetauto_slam/slam.launch slam_methods:=explore` + RViz. |
| **Navigation** | `~/jetauto_ws/src/jetauto_bringup/scripts/navigation.sh` | Runs `jetauto_navigation/navigation.launch map:=explore` + AMCL + RViz. |

### Verified Live ROS 1 Topics
* **Sensors:** `/scan` (filtered), `/scan_raw`, `/imu`, `/imu_corrected`, `/odom`, `/odom_raw`, `/tf`
* **Mapping:** `/map`, `/map_metadata`
* **Motion:** `/jetauto_controller/cmd_vel`, `/cmd_vel`, `/ros_robot_controller/set_motor`
* **Hardware I/O:** `/ros_robot_controller/battery`, `/ros_robot_controller/set_buzzer`, `/ros_robot_controller/set_led`, `/ros_robot_controller/set_oled`, `/ros_robot_controller/button`

---

## 7. Issues Encountered & How We Solved Them

| Issue | Root Cause | Solution |
| :--- | :--- | :--- |
| **SSH / NoMachine `Permission denied` with `ubuntu`** | `ubuntu` is the user inside the ROS 2 Docker container, not the host OS. | Log in with host credentials: **`jetauto` / `hiwonder`**. |
| **NoMachine "connection was lost"** | UDP multimedia transport mismatch between new Mac NoMachine client and Ubuntu 18.04 Jetson server. | Uncheck UDP in NoMachine settings + `sudo /usr/NX/bin/nxserver --restart`, or use our **Web Dashboard** instead. |
| **`orbbec_camera_node` logged `No device found`** | Camera shows up on USB (`2bc5:050f`), but ROS depth driver didn't bind RGB topic cleanly on first launch. | Added automatic OpenCV UVC `/dev/video*` fallback in `jetauto_web_server.py` so the live camera feed works immediately. |
| **`Start Auto` didn't move initially** | `explore_lite` sends goals to `move_base`, which isn't launched by standard `slam.launch`. | Built a standalone **Frontier Explorer + Obstacle Avoider** directly into `jetauto_web_server.py`. |
| **Robot drove into mapped corners & looped left/right** | 1-pixel shadow noise near walls looked like frontiers, and a short 0.9s avoidance timer flipped turn direction mid-corner. | Added **35 cm wall-clearance filter**, required `>=3` unknown neighbors, and implemented **committed corner-escape hysteresis** (`fd < 0.55m` locked until `fd >= 0.80m`). |
| **Floor-level human detection triggered on chair/table legs & `espeak` silent over SSH** | Floor-height camera sees shoes/legs (not full bodies for HOG), and `espeak` over headless SSH needs ALSA card routing. | Reverted camera to clean live view for Phase 1 so Auto SLAM stays rock-solid; scheduled dedicated ML human detection + ALSA speaker routing for Phase 2. |

---

## 8. Phase 2 Roadmap (What To Do Next)

**Scope is locked — see [`TEAM_TASKS.md`](TEAM_TASKS.md) for owners, status and ROS topic contracts.**

* Professor confirmed: **C++ (`roscpp`) is allowed** and **`gmapping` is fine**.
* Phase 2 tasks:
  * **#1** **Human detection + buzzer** — Aabed + Yousef Nader
  * **#5** **Glass & mirror detection** (mark glass/mirror spots as walls) — Refa3y
  * **#6** **Relocalization after pickup** — largely done in `main` (reffobic)
