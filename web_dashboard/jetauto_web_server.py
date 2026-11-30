#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
JetAuto Live Web Dashboard + Human-vs-Wall Safety + Voice + Relocalization Server
(ROS 1 Melodic / Python 2.7 & 3 compatible, zero external pip installs required)

Run on the JetAuto host while SLAM or Navigation is active:
    python ~/web_dashboard/jetauto_web_server.py
Then open in Chrome/Safari on your Mac:
    http://192.168.149.1:8080
"""

from __future__ import print_function
import base64
import json
import math
import os
import subprocess
import threading
import time

try:
    from http.server import BaseHTTPRequestHandler, HTTPServer
    from socketserver import ThreadingMixIn
except ImportError:
    from BaseHTTPServer import BaseHTTPRequestHandler, HTTPServer
    from SocketServer import ThreadingMixIn

import numpy as np
import rospy
import tf
from actionlib_msgs.msg import GoalID
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import Bool, Float32, UInt16
from std_srvs.srv import Empty

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False


PORT = int(os.environ.get("JETAUTO_WEB_PORT", "8080"))
CMD_VEL_TIMEOUT = 0.6       # Deadman watchdog (s)
MAX_LINEAR = 0.40           # Hard safety clamp (m/s)
MAX_ANGULAR = 1.20          # Hard safety clamp (rad/s)
HUMAN_STOP_DIST = 1.35      # Stop & warn when human is within this distance (m)
WALL_CLOSE_DIST = 0.45      # Threshold for classifying close static obstacle as wall (m)
CLEAR_CONFIRM_SEC = 2.0     # Seconds human must be gone before resuming
VOICE_COOLDOWN_SEC = 6.0    # Minimum seconds between spoken alerts
ULTRA_STALE_SEC = 0.5      # Ignore ultrasonic low-obstacle flag older than this (s)


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class JetAutoBridge(object):
    def __init__(self):
        self.lock = threading.Lock()

        # Map state
        self.map_version = 0
        self.map_meta = None
        self.map_b64 = ""

        # Pose state
        self.pose = {"x": 0.0, "y": 0.0, "yaw": 0.0, "frame": "odom"}

        # LiDAR state
        self.scan_points = []
        self.scan_frame = "map"
        self.scan_hz = 0.0
        self._last_scan_time = 0.0
        self.min_front_dist = None
        self.min_left_dist = None
        self.min_right_dist = None
        self.min_any_dist = None
        self.min_any_angle_deg = None
        # Floor-level LiDAR dynamic-obstacle vs. static-furniture/wall classifier
        self.lidar_leg_dist = None
        self.lidar_leg_count = 0
        self.lidar_moving_leg_dist = None
        self.lidar_wall_front = False
        self._prev_cluster_history = []  # list of (timestamp, [(wx, wy), ...])
        self._human_confirm_streak = 0   # require consecutive frames to eliminate glitches

        # Autonomous frontier explorer state
        self._auto_turn_dir = 1.0
        self._auto_escaping = False
        self._auto_avoid_until = 0.0
        self._auto_frontier_yaw = None
        self._auto_last_frontier_calc = 0.0
        self._auto_no_frontier_count = 0
        self._raw_map_grid = None
        self._raw_map_meta = None

        # Ultrasonic low-obstacle guard (task #2, jetauto_ultrasonic package)
        self.ultra_dist = None
        self.ultra_low_obstacle = False
        self.ultra_lidar_missed = False
        self._ultra_last_time = 0.0
        self._aug_map_time = 0.0
        self.map_source = "/map"

        # Battery & Telemetry
        self.battery_v = None
        self.odom_vel = {"vx": 0.0, "vy": 0.0, "wz": 0.0}

        # Control & Autonomous state
        self.estop = False
        self.auto_mode = False
        self._auto_paused_by_human = False
        self.cmd_vel = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
        self.last_cmd_time = 0.0
        self._explore_proc = None
        self._gmapping_proc = None

        # Human detection deferred to Phase 2 (camera is view-only in Phase 1)
        self.human_guard_enabled = False
        self.safety_state = "CLEAR"
        self.obstacle_type = "CLEAR"
        self.human_detected = False
        self.human_count = 0
        self.human_dist = None
        self._human_last_seen = 0.0
        self._last_voice_time = 0.0

        # Camera / Vision state
        self.camera_source = "none"
        self._latest_rgb = None
        self._latest_depth = None
        self._last_ros_rgb_time = 0.0
        self._latest_jpeg = None
        self._jpeg_cond = threading.Condition()

        # Relocation / IMU lift detection
        self.relocated_warning = False
        self.relocalizing = False
        self._relocalize_until = 0.0

        # TF listener
        self.tf_listener = tf.TransformListener()

        # Publishers
        self.pub_jetauto_cmd = rospy.Publisher(
            "/jetauto_controller/cmd_vel", Twist, queue_size=1
        )
        self.pub_cmd = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        # Tells obstacle_feedback_node to beep when we cancel a forward command
        self.pub_intervened = rospy.Publisher("/safety_gate/intervened", Bool, queue_size=1)
        self.pub_cancel_nav = rospy.Publisher(
            "/move_base/cancel", GoalID, queue_size=1
        )
        self.pub_initialpose = rospy.Publisher(
            "/initialpose", PoseWithCovarianceStamped, queue_size=1
        )

        # Subscribers
        rospy.Subscriber("/map", OccupancyGrid, self._on_slam_map, queue_size=1)
        # /map + obstacles the LiDAR can't see (jetauto_ultrasonic/obstacle_marker_node); preferred when present
        rospy.Subscriber("/map_augmented", OccupancyGrid, self._on_aug_map, queue_size=1)
        rospy.Subscriber("/scan", LaserScan, self._on_scan, queue_size=1)
        rospy.Subscriber("/odom", Odometry, self._on_odom, queue_size=1)
        rospy.Subscriber("/imu", Imu, self._on_imu, queue_size=1)
        rospy.Subscriber(
            "/ros_robot_controller/battery", UInt16, self._on_battery, queue_size=1
        )

        # Ultrasonic low-obstacle guard (published by jetauto_ultrasonic/low_obstacle_guard_node)
        rospy.Subscriber(
            "/ultrasonic/low_obstacle", Bool, self._on_ultra_block, queue_size=1
        )
        rospy.Subscriber(
            "/ultrasonic/filtered_range", Float32, self._on_ultra_range, queue_size=1
        )
        rospy.Subscriber(
            "/ultrasonic/lidar_missed", Bool, self._on_ultra_missed, queue_size=1
        )

        # Subscribe to Astra Pro Plus RGB & Depth topics
        rospy.Subscriber(
            "/depth_cam/color/image_raw", Image, self._on_ros_rgb, queue_size=1
        )
        rospy.Subscriber(
            "/depth_cam/depth/image_raw", Image, self._on_ros_depth, queue_size=1
        )

        # Background vision thread (human vs. wall detector + MJPEG encoder)
        if HAS_CV2:
            self._vision_thread = threading.Thread(target=self._vision_loop)
            self._vision_thread.daemon = True
            self._vision_thread.start()

        # Background 20 Hz control / safety / pose tick
        self._timer = rospy.Timer(rospy.Duration(0.05), self._on_tick)

    # ------------------------------------------------------------------
    # Audio / Voice Alert Helper (Jetson ALSA + espeak --stdout | aplay)
    # ------------------------------------------------------------------
    def speak(self, text, force=False):
        now = time.time()
        if not force and (now - self._last_voice_time) < VOICE_COOLDOWN_SEC:
            return False, "Voice cooldown active"
        self._last_voice_time = now
        # Pipe espeak WAV into aplay (works reliably over SSH / ALSA on Jetson Nano)
        safe_text = text.replace('"', "'")
        cmd = 'espeak -s 145 -a 180 --stdout "%s" | aplay -q' % safe_text
        try:
            proc = subprocess.Popen(
                cmd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE
            )
            if force:
                _, err = proc.communicate()
                err_txt = err.decode("utf-8", "ignore").strip()
                if proc.returncode == 0:
                    return True, "Jetson spoke: " + text
                return False, "Jetson audio error: " + (err_txt or "no speaker output")
            return True, "Speaking on Jetson..."
        except Exception as e:
            return False, str(e)

    # ------------------------------------------------------------------
    # ROS Subscribers
    # ------------------------------------------------------------------
    def _on_slam_map(self, msg):
        # Ignore the raw SLAM map while the augmented one is alive (it already contains it).
        if (time.time() - self._aug_map_time) < 5.0:
            return
        self.map_source = "/map"
        self._on_map(msg)

    def _on_aug_map(self, msg):
        self._aug_map_time = time.time()
        self.map_source = "/map_augmented"
        self._on_map(msg)

    def _on_map(self, msg):
        w = msg.info.width
        h = msg.info.height
        raw = bytearray(w * h)
        data = msg.data
        for i, v in enumerate(data):
            if v < 0:
                raw[i] = 0
            elif v >= 50:
                raw[i] = 2
            else:
                raw[i] = 1

        encoded = base64.b64encode(bytes(raw)).decode("ascii")
        meta = {
            "width": w,
            "height": h,
            "resolution": round(msg.info.resolution, 5),
            "origin_x": round(msg.info.origin.position.x, 4),
            "origin_y": round(msg.info.origin.position.y, 4),
        }
        with self.lock:
            self.map_meta = meta
            self.map_b64 = encoded
            self.map_version += 1
            self._raw_map_grid = raw
            self._raw_map_meta = meta

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        _, _, yaw = tf.transformations.euler_from_quaternion(
            [q.x, q.y, q.z, q.w]
        )
        with self.lock:
            self.odom_vel = {
                "vx": round(msg.twist.twist.linear.x, 3),
                "vy": round(msg.twist.twist.linear.y, 3),
                "wz": round(msg.twist.twist.angular.z, 3),
            }
            if self.pose["frame"] != "map":
                self.pose = {
                    "x": round(msg.pose.pose.position.x, 4),
                    "y": round(msg.pose.pose.position.y, 4),
                    "yaw": round(yaw, 4),
                    "frame": "odom",
                }

    def _on_imu(self, msg):
        # Detect if the robot was picked up or tilted sharply by hand
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z
        accel_mag = math.sqrt(ax * ax + ay * ay + az * az)
        # Normal flat resting gravity is ~9.8 m/s^2 on Z; large tilt or lift triggers warning
        if accel_mag > 1.0:
            tilt_rad = math.acos(max(-1.0, min(1.0, abs(az) / accel_mag)))
            if tilt_rad > math.radians(28.0) or abs(accel_mag - 9.81) > 6.0:
                with self.lock:
                    self.relocated_warning = True

    def _on_battery(self, msg):
        val = float(msg.data)
        if val > 100.0:
            val = val / 1000.0
        with self.lock:
            self.battery_v = round(val, 2)

    def _on_ultra_block(self, msg):
        with self.lock:
            self.ultra_low_obstacle = bool(msg.data)
            self._ultra_last_time = time.time()

    def _on_ultra_range(self, msg):
        d = float(msg.data)
        with self.lock:
            self.ultra_dist = round(d, 3) if not (math.isinf(d) or math.isnan(d)) else None

    def _on_ultra_missed(self, msg):
        with self.lock:
            self.ultra_lidar_missed = bool(msg.data)

    def _low_obstacle_active(self, now=None):
        """True if the ultrasonic guard says something low is right in front. Call with self.lock held."""
        now = time.time() if now is None else now
        return self.ultra_low_obstacle and (now - self._ultra_last_time) < ULTRA_STALE_SEC

    def _gate_forward(self, twist, now=None):
        """Zero any forward motion while a low obstacle is ahead (reverse/strafe/turn still allowed)."""
        if twist.linear.x > 0.0 and self._low_obstacle_active(now):
            twist.linear.x = 0.0
            self.pub_intervened.publish(Bool(data=True))
        return twist

    def _on_ros_rgb(self, msg):
        if not HAS_CV2:
            return
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                (msg.height, msg.width, -1)
            )
            if msg.encoding.lower() == "rgb8":
                frame = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            else:
                frame = arr.copy()
            with self.lock:
                self._latest_rgb = frame
                self._last_ros_rgb_time = time.time()
                self.camera_source = "ros:/depth_cam"
        except Exception:
            pass

    def _on_ros_depth(self, msg):
        try:
            if msg.encoding in ("16UC1", "mono16"):
                depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(
                    (msg.height, msg.width)
                )
                with self.lock:
                    self._latest_depth = depth
        except Exception:
            pass

    def _on_scan(self, msg):
        now = time.time()
        dt = now - self._last_scan_time
        self._last_scan_time = now
        hz = round(1.0 / dt, 1) if dt > 0.01 else 0.0

        tx, ty, tyaw = 0.0, 0.0, 0.0
        target_frame = "map"
        scan_frame_id = msg.header.frame_id.lstrip("/")
        try:
            trans, rot = self.tf_listener.lookupTransform(
                "map", scan_frame_id, rospy.Time(0)
            )
            tx, ty = trans[0], trans[1]
            _, _, tyaw = tf.transformations.euler_from_quaternion(rot)
        except Exception:
            target_frame = "base_footprint"
            try:
                trans, rot = self.tf_listener.lookupTransform(
                    "base_footprint", scan_frame_id, rospy.Time(0)
                )
                tx, ty = trans[0], trans[1]
                _, _, tyaw = tf.transformations.euler_from_quaternion(rot)
            except Exception:
                target_frame = "lidar"

        base_tx, base_ty, base_yaw = 0.0, 0.0, 0.0
        has_base_tf = False
        try:
            b_trans, b_rot = self.tf_listener.lookupTransform(
                "base_footprint", scan_frame_id, rospy.Time(0)
            )
            base_tx, base_ty = b_trans[0], b_trans[1]
            _, _, base_yaw = tf.transformations.euler_from_quaternion(b_rot)
            has_base_tf = True
        except Exception:
            pass

        n = len(msg.ranges)
        step = max(1, n // 240)
        cos_t = math.cos(tyaw)
        sin_t = math.sin(tyaw)

        pts = []
        min_front = None
        min_left = None
        min_right = None
        min_any = None
        min_any_ang = None
        front_polar = []  # (b_ang, b_dist, bx, by) for leg-cluster vs wall segmentation

        angle = msg.angle_min
        inc = msg.angle_increment
        r_min = max(msg.range_min, 0.05)
        r_max = min(msg.range_max, 12.0)

        for i in range(0, n, step):
            r = msg.ranges[i]
            ang = angle + i * inc
            if not math.isnan(r) and not math.isinf(r) and r_min <= r <= r_max:
                lx = r * math.cos(ang)
                ly = r * math.sin(ang)
                wx = tx + lx * cos_t - ly * sin_t
                wy = ty + lx * sin_t + ly * cos_t
                pts.append([round(wx, 3), round(wy, 3)])

                if has_base_tf:
                    bx = base_tx + lx * math.cos(base_yaw) - ly * math.sin(base_yaw)
                    by = base_ty + lx * math.sin(base_yaw) + ly * math.cos(base_yaw)
                    b_dist = math.hypot(bx, by)
                    b_ang = math.atan2(by, bx)
                else:
                    bx, by = lx, ly
                    b_dist = r
                    b_ang = ang

                if min_any is None or b_dist < min_any:
                    min_any = b_dist
                    min_any_ang = math.degrees(b_ang)

                # Front 60 deg (-30..+30), Left (+30..+95), Right (-95..-30)
                if abs(b_ang) <= math.radians(30.0):
                    if min_front is None or b_dist < min_front:
                        min_front = b_dist
                elif math.radians(30.0) < b_ang <= math.radians(95.0):
                    if min_left is None or b_dist < min_left:
                        min_left = b_dist
                elif -math.radians(95.0) <= b_ang < -math.radians(30.0):
                    if min_right is None or b_dist < min_right:
                        min_right = b_dist

                # Collect front +-45 deg points within 1.5m for leg vs. wall clustering
                if abs(b_ang) <= math.radians(45.0) and b_dist <= 1.5:
                    front_polar.append((b_ang, b_dist, bx, by, wx, wy))

        # Segment front_polar by angle into contiguous clusters (split on >0.16m jump)
        front_polar.sort(key=lambda item: item[0])
        clusters = []
        cur = []
        for item in front_polar:
            if not cur:
                cur = [item]
            else:
                prev = cur[-1]
                jump = math.hypot(item[2] - prev[2], item[3] - prev[3])
                if jump <= 0.16:
                    cur.append(item)
                else:
                    clusters.append(cur)
                    cur = [item]
        if cur:
            clusters.append(cur)

        # Distinguish MOVING human legs from STATIC chair/table legs using:
        # 1) Map background subtraction (ignore anything already mapped as static wall/furniture)
        # 2) True continuous displacement (0.12m..0.45m in ~0.5s — NOT sudden occlusion appearance!)
        leg_dists = []
        leg_world_centers = []
        wall_front = False

        with self.lock:
            map_grid = self._raw_map_grid
            map_meta = self._raw_map_meta

        for cl in clusters:
            if len(cl) < 2:
                continue
            width = math.hypot(cl[-1][2] - cl[0][2], cl[-1][3] - cl[0][3])
            c_dist = min(p[1] for p in cl)
            cwx = sum(p[4] for p in cl) / float(len(cl))
            cwy = sum(p[5] for p in cl) / float(len(cl))

            # If this cluster sits on an already-mapped static obstacle, it is furniture/wall!
            is_mapped_static = (
                target_frame == "map"
                and self._is_static_on_map(map_grid, map_meta, cwx, cwy, radius_cells=3)
            )
            if is_mapped_static:
                if c_dist <= 0.65:
                    wall_front = True
                continue

            # Unmapped narrow cluster in free space (possible person leg/shoe)
            if 0.09 <= width <= 0.34 and c_dist <= HUMAN_STOP_DIST:
                leg_dists.append(c_dist)
                leg_world_centers.append((cwx, cwy, c_dist))
            elif c_dist <= 0.60:
                wall_front = True

        # Only count as a moving human if we match the SAME cluster moving smoothly (0.12m..0.45m)
        # (Ignores newly uncovered static chairs when rounding a corner!)
        moving_leg_dist = None
        if target_frame == "map" and leg_world_centers:
            ref_centers = None
            for ts, centers in self._prev_cluster_history:
                age = now - ts
                if 0.35 <= age <= 0.90:
                    ref_centers = centers
                    break
            if ref_centers is not None and len(ref_centers) > 0:
                for (cwx, cwy, c_dist) in leg_world_centers:
                    nearest = min(
                        math.hypot(cwx - rwx, cwy - rwy) for (rwx, rwy) in ref_centers
                    )
                    # True human step: moved 12cm..45cm (not static <10cm, not brand-new >50cm occlusion)
                    if 0.12 <= nearest <= 0.45:
                        if moving_leg_dist is None or c_dist < moving_leg_dist:
                            moving_leg_dist = c_dist

            self._prev_cluster_history.append(
                (now, [(c[0], c[1]) for c in leg_world_centers])
            )
            self._prev_cluster_history = [
                h for h in self._prev_cluster_history if (now - h[0]) <= 1.5
            ]

        with self.lock:
            self.scan_points = pts
            self.scan_frame = target_frame
            self.scan_hz = hz
            self.min_front_dist = round(min_front, 2) if min_front is not None else None
            self.min_left_dist = round(min_left, 2) if min_left is not None else None
            self.min_right_dist = round(min_right, 2) if min_right is not None else None
            self.min_any_dist = round(min_any, 2) if min_any is not None else None
            self.min_any_angle_deg = (
                round(min_any_ang, 0) if min_any_ang is not None else None
            )
            self.lidar_leg_count = len(leg_dists)
            self.lidar_leg_dist = round(min(leg_dists), 2) if leg_dists else None
            self.lidar_moving_leg_dist = (
                round(moving_leg_dist, 2) if moving_leg_dist is not None else None
            )
            self.lidar_wall_front = wall_front

    # ------------------------------------------------------------------
    # Vision Thread: Clean Live Camera View Only (ML deferred to Phase 2)
    # ------------------------------------------------------------------
    def _vision_loop(self):
        uvc_cap = None
        last_uvc_try = 0.0

        while not rospy.is_shutdown():
            now = time.time()
            frame = None

            with self.lock:
                ros_fresh = (now - self._last_ros_rgb_time) < 2.5
                if ros_fresh and self._latest_rgb is not None:
                    frame = self._latest_rgb.copy()
                front_lidar = self.min_front_dist

            # Automatic UVC fallback (Astra Pro Plus exposes RGB as /dev/video*)
            if frame is None:
                if uvc_cap is None and (now - last_uvc_try) > 3.0:
                    last_uvc_try = now
                    for dev_idx in (0, 1, 2):
                        cap = cv2.VideoCapture(dev_idx)
                        if cap.isOpened():
                            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
                            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
                            ok, test_img = cap.read()
                            if ok and test_img is not None:
                                uvc_cap = cap
                                with self.lock:
                                    self.camera_source = "uvc:/dev/video%d" % dev_idx
                                break
                            cap.release()
                if uvc_cap is not None:
                    ok, img = uvc_cap.read()
                    if ok and img is not None:
                        frame = img
                    else:
                        uvc_cap.release()
                        uvc_cap = None
                        with self.lock:
                            self.camera_source = "none"
            elif uvc_cap is not None:
                uvc_cap.release()
                uvc_cap = None

            with self.lock:
                self.obstacle_type = (
                    "WALL"
                    if (front_lidar is not None and front_lidar <= WALL_CLOSE_DIST)
                    else "CLEAR"
                )
                self.safety_state = "CLEAR"
                self.human_detected = False
                self.human_count = 0
                self.human_dist = None

            if frame is None:
                time.sleep(0.15)
                continue

            small = cv2.resize(frame, (320, 240))
            ok, buf = cv2.imencode(".jpg", small, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
            if ok:
                with self._jpeg_cond:
                    self._latest_jpeg = buf.tobytes()
                    self._jpeg_cond.notify_all()

            time.sleep(0.06)

    def _estimate_box_dist(self, depth, x, y, w, h, fallback_dist):
        if depth is not None:
            dh, dw = depth.shape[:2]
            cx = int((x + w * 0.5) * dw / 320.0)
            cy = int((y + h * 0.5) * dh / 240.0)
            roi = depth[
                max(0, cy - 12):min(dh, cy + 12),
                max(0, cx - 12):min(dw, cx + 12),
            ]
            valid = roi[(roi > 200) & (roi < 6000)]
            if valid.size > 0:
                return float(np.median(valid)) / 1000.0
        return fallback_dist

    # ------------------------------------------------------------------
    # 20 Hz Safety State Machine + Deadman Watchdog + Relocalize Spin
    # ------------------------------------------------------------------
    def _on_tick(self, _event):
        now = time.time()

        # 1. Update robot pose in map frame
        try:
            trans, rot = self.tf_listener.lookupTransform(
                "map", "base_footprint", rospy.Time(0)
            )
            _, _, yaw = tf.transformations.euler_from_quaternion(rot)
            with self.lock:
                self.pose = {
                    "x": round(trans[0], 4),
                    "y": round(trans[1], 4),
                    "yaw": round(yaw, 4),
                    "frame": "map",
                }
        except Exception:
            pass

        # 2. Human Safety State Machine
        should_speak = False
        should_pause_auto = False
        should_resume_auto = False

        with self.lock:
            guard = self.human_guard_enabled
            obs = self.obstacle_type
            last_seen = self._human_last_seen

            if not guard:
                self.safety_state = "CLEAR"
            else:
                if obs == "HUMAN":
                    if self.safety_state != "HUMAN_HOLD":
                        should_speak = True
                        if self.auto_mode:
                            should_pause_auto = True
                            self._auto_paused_by_human = True
                    self.safety_state = "HUMAN_HOLD"
                elif self.safety_state == "HUMAN_HOLD":
                    self.safety_state = "CLEAR_CONFIRM"
                elif self.safety_state == "CLEAR_CONFIRM":
                    if (now - last_seen) >= CLEAR_CONFIRM_SEC:
                        self.safety_state = "CLEAR"
                        if self._auto_paused_by_human and not self.estop:
                            should_resume_auto = True
                            self._auto_paused_by_human = False

            hold_for_human = guard and self.safety_state in ("HUMAN_HOLD", "CLEAR_CONFIRM")

        if should_speak:
            self.speak("Excuse me, person detected ahead. Please step aside.")
        if should_pause_auto:
            self._stop_explore_process(keep_paused_flag=True)
        if should_resume_auto:
            self.set_auto_mode(True)

        # 3. Relocalization Spin (if active)
        spin_twist = None
        with self.lock:
            if self.relocalizing:
                if self.estop or hold_for_human or now >= self._relocalize_until:
                    self.relocalizing = False
                    self.relocated_warning = False
                else:
                    spin_twist = Twist()
                    spin_twist.angular.z = 0.50

        if spin_twist is not None:
            self.pub_jetauto_cmd.publish(spin_twist)
            self.pub_cmd.publish(spin_twist)
            return

        # 4. E-STOP / Human Hold / Built-in Autonomous Explorer / Deadman Watchdog
        publish_stop = False
        twist = None
        with self.lock:
            if self.estop or hold_for_human:
                self.cmd_vel = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
                publish_stop = True
            elif self.auto_mode:
                twist = self._compute_auto_explore_twist(now)
            elif self.last_cmd_time > 0.0:
                if (now - self.last_cmd_time) > CMD_VEL_TIMEOUT:
                    self.cmd_vel = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
                    self.last_cmd_time = 0.0
                    publish_stop = True
                else:
                    twist = Twist()
                    twist.linear.x = self.cmd_vel["vx"]
                    twist.linear.y = self.cmd_vel["vy"]
                    twist.angular.z = self.cmd_vel["wz"]

        if publish_stop:
            zero = Twist()
            self.pub_jetauto_cmd.publish(zero)
            self.pub_cmd.publish(zero)
        elif twist is not None:
            with self.lock:
                self._gate_forward(twist, now)
            self.pub_jetauto_cmd.publish(twist)
            self.pub_cmd.publish(twist)

    def _compute_auto_explore_twist(self, now):
        """
        Built-in standalone Autonomous Frontier Explorer + Committed Corner-Escape Avoider.
        Must be called while holding self.lock.
        """
        t = Twist()
        fd = self.min_front_dist if self.min_front_dist is not None else 2.0
        if self._low_obstacle_active(now):
            fd = min(fd, 0.30)  # low object the LiDAR can't see -> back off and turn
        ld = self.min_left_dist if self.min_left_dist is not None else 2.0
        rd = self.min_right_dist if self.min_right_dist is not None else 2.0

        # 1) Committed Corner-Escape Hysteresis (prevents left-right looping in corners!)
        # Enter escape when fd < 0.55m; lock ONE turn direction and keep turning until fd >= 0.80m
        if not self._auto_escaping and fd < 0.55:
            self._auto_escaping = True
            self._auto_turn_dir = 1.0 if ld >= rd else -1.0
            self._auto_avoid_until = now + 1.0

        if self._auto_escaping:
            # Stay locked in the same turn direction until clearly facing open space (>= 0.80m)
            if fd >= 0.80 and now >= self._auto_avoid_until:
                self._auto_escaping = False
            else:
                t.linear.x = -0.06 if fd < 0.34 else 0.0
                t.angular.z = 0.60 * self._auto_turn_dir
                return t

        # 2) Periodically find nearest REAL open unexplored frontier on /map (every 1.5s)
        if (now - self._auto_last_frontier_calc) > 1.5 and self._raw_map_grid is not None:
            self._auto_last_frontier_calc = now
            self._auto_frontier_yaw = self._find_frontier_heading()
            if self._auto_frontier_yaw is None:
                self._auto_no_frontier_count += 1
                if self._auto_no_frontier_count >= 3:
                    self.auto_mode = False
                    self._auto_no_frontier_count = 0
                    return Twist()
            else:
                self._auto_no_frontier_count = 0

        # 3) Drive forward smoothly in open space, steering toward open frontier
        t.linear.x = 0.16
        wz = 0.0
        if self._auto_frontier_yaw is not None and fd > 0.75:
            err = math.atan2(
                math.sin(self._auto_frontier_yaw - self.pose["yaw"]),
                math.cos(self._auto_frontier_yaw - self.pose["yaw"]),
            )
            wz = max(-0.40, min(0.40, 0.7 * err))

        # Gentle side-wall centering
        if ld < 0.42 and rd >= 0.42:
            wz -= 0.30
        elif rd < 0.42 and ld >= 0.42:
            wz += 0.30

        t.angular.z = max(-0.55, min(0.55, wz))
        return t

    def _is_static_on_map(self, grid, meta, wx, wy, radius_cells=3):
        """Return True if (wx, wy) is near an already-mapped occupied wall/furniture cell."""
        if grid is None or meta is None:
            return False
        w = meta["width"]
        h = meta["height"]
        res = meta["resolution"]
        gx = int((wx - meta["origin_x"]) / res)
        gy = int((wy - meta["origin_y"]) / res)
        if gx < radius_cells or gx >= w - radius_cells or gy < radius_cells or gy >= h - radius_cells:
            return False
        for dy in range(-radius_cells, radius_cells + 1):
            row = (gy + dy) * w
            for dx in range(-radius_cells, radius_cells + 1):
                if grid[row + gx + dx] == 2:
                    return True
        return False

    def _find_frontier_heading(self):
        """
        Find heading angle (in map frame) toward a GENUINE open unexplored frontier:
        - Must be in free space (1) with >=3 unknown neighbors (0) in a 3x3 window
        - Must be at least 35cm (7 cells) away from any known wall (2) so it NEVER drives into mapped corners!
        """
        grid = self._raw_map_grid
        meta = self._raw_map_meta
        if grid is None or meta is None:
            return None
        w = meta["width"]
        h = meta["height"]
        res = meta["resolution"]
        ox = meta["origin_x"]
        oy = meta["origin_y"]
        rx = self.pose["x"]
        ry = self.pose["y"]

        wall_clear = 7  # 7 * 0.05m = 35cm clearance from any already-mapped wall/corner
        best_d2 = None
        best_ang = None

        for gy in range(wall_clear, h - wall_clear, 4):
            row = gy * w
            for gx in range(wall_clear, w - wall_clear, 4):
                if grid[row + gx] != 1:
                    continue

                # Must border a real chunk of unknown space (>=3 unknown cells nearby), not 1-pixel noise
                unk = 0
                for dy in (-2, 0, 2):
                    r2 = (gy + dy) * w
                    for dx in (-2, 0, 2):
                        if grid[r2 + gx + dx] == 0:
                            unk += 1
                if unk < 3:
                    continue

                # Reject corners / wall edges (any wall cell within 35cm)
                near_wall = False
                for dy in range(-wall_clear, wall_clear + 1, 2):
                    r2 = (gy + dy) * w
                    for dx in range(-wall_clear, wall_clear + 1, 2):
                        if grid[r2 + gx + dx] == 2:
                            near_wall = True
                            break
                    if near_wall:
                        break
                if near_wall:
                    continue

                wx = ox + (gx + 0.5) * res
                wy = oy + (gy + 0.5) * res
                d2 = (wx - rx) ** 2 + (wy - ry) ** 2
                # Ignore already-here (<0.8m) or very distant (>7m)
                if 0.64 < d2 < 49.0 and (best_d2 is None or d2 < best_d2):
                    best_d2 = d2
                    best_ang = math.atan2(wy - ry, wx - rx)
        return best_ang

    # ------------------------------------------------------------------
    # Control Actions
    # ------------------------------------------------------------------
    def set_cmd_vel(self, vx, vy, wz):
        vx = max(-MAX_LINEAR, min(MAX_LINEAR, float(vx)))
        vy = max(-MAX_LINEAR, min(MAX_LINEAR, float(vy)))
        wz = max(-MAX_ANGULAR, min(MAX_ANGULAR, float(wz)))
        with self.lock:
            if self.estop or (
                self.human_guard_enabled and self.safety_state in ("HUMAN_HOLD", "CLEAR_CONFIRM")
            ):
                return False
            self.cmd_vel = {"vx": vx, "vy": vy, "wz": wz}
            self.last_cmd_time = time.time()
            t = Twist()
            t.linear.x = vx
            t.linear.y = vy
            t.angular.z = wz
            self._gate_forward(t)
        self.pub_jetauto_cmd.publish(t)
        self.pub_cmd.publish(t)
        return True

    def set_estop(self, engaged):
        with self.lock:
            self.estop = bool(engaged)
            self.relocalizing = False
            self._auto_paused_by_human = False
            self.cmd_vel = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
            self.last_cmd_time = 0.0
        zero = Twist()
        self.pub_jetauto_cmd.publish(zero)
        self.pub_cmd.publish(zero)
        if engaged:
            self.pub_cancel_nav.publish(GoalID())
            self._stop_explore_process()

    def _stop_explore_process(self, keep_paused_flag=False):
        self.pub_cancel_nav.publish(GoalID())
        if self._explore_proc is not None and self._explore_proc.poll() is None:
            try:
                self._explore_proc.terminate()
            except Exception:
                pass
            self._explore_proc = None
        for node_name in ("/explore", "/explore_node"):
            try:
                subprocess.call(
                    ["rosnode", "kill", node_name],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                )
            except Exception:
                pass
        with self.lock:
            self.auto_mode = False
            if not keep_paused_flag:
                self._auto_paused_by_human = False

    def set_auto_mode(self, enabled):
        if enabled:
            with self.lock:
                if self.estop:
                    return False, "Release E-STOP before starting Autonomous Mode."
                self.auto_mode = True
                self._auto_escaping = False
                self._auto_avoid_until = 0.0
                self._auto_last_frontier_calc = 0.0
            return True, "Autonomous Frontier Explorer started!"
        else:
            self._stop_explore_process()
            zero = Twist()
            self.pub_jetauto_cmd.publish(zero)
            self.pub_cmd.publish(zero)
            return True, "Autonomous exploration stopped (manual mode)."

    def set_human_guard(self, enabled):
        with self.lock:
            self.human_guard_enabled = bool(enabled)
            if not enabled:
                self.safety_state = "CLEAR"
        return True, "Human Safety Guard " + ("ENABLED" if enabled else "DISABLED")

    def trigger_relocalize(self):
        with self.lock:
            if self.estop:
                return False, "Release E-STOP before re-localizing."
        # Try calling AMCL /global_localization service (available in navigation.launch)
        try:
            rospy.wait_for_service("/global_localization", timeout=1.2)
            global_loc = rospy.ServiceProxy("/global_localization", Empty)
            global_loc()
            with self.lock:
                self.relocalizing = True
                self._relocalize_until = time.time() + 4.5
                self.relocated_warning = False
            self.speak("Re-localizing position.")
            return True, "AMCL global localization triggered — spinning gently for 4.5s."
        except Exception:
            with self.lock:
                self.relocated_warning = False
            return (
                False,
                "AMCL /global_localization not active (you are in SLAM mode). "
                "Global auto-relocalize works on a saved map in navigation.launch, or use Set Pose.",
            )

    def set_initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        q = tf.transformations.quaternion_from_euler(0.0, 0.0, float(yaw))
        msg.pose.pose.orientation.x = q[0]
        msg.pose.pose.orientation.y = q[1]
        msg.pose.pose.orientation.z = q[2]
        msg.pose.pose.orientation.w = q[3]
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        self.pub_initialpose.publish(msg)
        with self.lock:
            self.relocated_warning = False
        return True, "Published /initialpose (%.2f, %.2f, %.0f deg)" % (
            float(x), float(y), math.degrees(float(yaw))
        )

    def reset_map(self):
        self._stop_explore_process()
        zero = Twist()
        self.pub_jetauto_cmd.publish(zero)
        self.pub_cmd.publish(zero)

        for ext in (".pgm", ".yaml"):
            p = os.path.expanduser("~/my_map" + ext)
            if os.path.exists(p):
                try:
                    os.remove(p)
                except OSError:
                    pass

        with self.lock:
            self.map_meta = None
            self.map_b64 = ""
            self.map_version += 1
            self._aug_map_time = 0.0

        # Forget ultrasonic / glass virtual obstacles from the old map (if the marker node runs)
        try:
            rospy.wait_for_service("/virtual_obstacles/clear", timeout=0.5)
            rospy.ServiceProxy("/virtual_obstacles/clear", Empty)()
        except Exception:
            pass

        if self._gmapping_proc is not None and self._gmapping_proc.poll() is None:
            try:
                self._gmapping_proc.terminate()
                self._gmapping_proc.wait()
            except Exception:
                pass
            self._gmapping_proc = None

        try:
            subprocess.call(
                ["rosnode", "kill", "/jetauto_slam_gmapping"],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
        except Exception:
            pass

        time.sleep(1.0)
        self._gmapping_proc = subprocess.Popen(
            ["rosrun", "gmapping", "slam_gmapping", "__name:=jetauto_slam_gmapping"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        return True, "Map cleared and fresh SLAM started!"

    def get_state(self):
        with self.lock:
            return {
                "timestamp": time.time(),
                "pose": self.pose,
                "odom_vel": self.odom_vel,
                "cmd_vel": self.cmd_vel,
                "estop": self.estop,
                "auto_mode": self.auto_mode,
                "battery_v": self.battery_v,
                "scan_hz": self.scan_hz,
                "scan_frame": self.scan_frame,
                "scan_points": self.scan_points,
                "min_front_dist": self.min_front_dist,
                "min_any_dist": self.min_any_dist,
                "min_any_angle_deg": self.min_any_angle_deg,
                "map_version": self.map_version,
                "map_meta": self.map_meta,
                # Human vs. Wall Safety
                "human_guard_enabled": self.human_guard_enabled,
                "safety_state": self.safety_state,
                "obstacle_type": self.obstacle_type,
                "human_detected": self.human_detected,
                "human_count": self.human_count,
                "human_dist": self.human_dist,
                "camera_source": self.camera_source,
                # Ultrasonic low-obstacle guard
                "ultra_dist": self.ultra_dist,
                "ultra_low_obstacle": self._low_obstacle_active(),
                "ultra_lidar_missed": self.ultra_lidar_missed,
                "map_source": self.map_source,
                "ultra_online": (time.time() - self._ultra_last_time) < ULTRA_STALE_SEC,
                # Relocation
                "relocated_warning": self.relocated_warning,
                "relocalizing": self.relocalizing,
            }

    def get_map(self):
        with self.lock:
            return {
                "version": self.map_version,
                "meta": self.map_meta,
                "data_b64": self.map_b64,
            }


BRIDGE = None
STATIC_DIR = os.path.dirname(os.path.abspath(__file__))


class DashboardHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return

    def _send_json(self, payload, status=200):
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _read_json_body(self):
        length = int(self.headers.get("Content-Length", 0))
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        return json.loads(raw.decode("utf-8"))

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/" or path == "/index.html":
            index_path = os.path.join(STATIC_DIR, "index.html")
            try:
                with open(index_path, "rb") as f:
                    content = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(content)))
                self.end_headers()
                self.wfile.write(content)
            except IOError:
                self._send_json({"error": "index.html not found"}, status=404)
        elif path == "/api/state":
            self._send_json(BRIDGE.get_state())
        elif path == "/api/map":
            self._send_json(BRIDGE.get_map())
        elif path == "/api/camera.mjpg":
            self.send_response(200)
            self.send_header(
                "Content-Type", "multipart/x-mixed-replace; boundary=frame"
            )
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while not rospy.is_shutdown():
                    with BRIDGE._jpeg_cond:
                        BRIDGE._jpeg_cond.wait(1.0)
                        jpg = BRIDGE._latest_jpeg
                    if jpg is None:
                        continue
                    self.wfile.write(b"--frame\r\n")
                    self.wfile.write(b"Content-Type: image/jpeg\r\n")
                    self.wfile.write(
                        ("Content-Length: %d\r\n\r\n" % len(jpg)).encode("ascii")
                    )
                    self.wfile.write(jpg)
                    self.wfile.write(b"\r\n")
            except Exception:
                return
        else:
            self._send_json({"error": "Not found"}, status=404)

    def do_POST(self):
        path = self.path.split("?")[0]
        try:
            body = self._read_json_body()
        except Exception:
            self._send_json({"error": "Invalid JSON"}, status=400)
            return

        if path == "/api/cmd_vel":
            ok = BRIDGE.set_cmd_vel(
                body.get("vx", 0.0), body.get("vy", 0.0), body.get("wz", 0.0)
            )
            self._send_json({"ok": ok, "estop": BRIDGE.estop})
        elif path == "/api/estop":
            BRIDGE.set_estop(body.get("engaged", True))
            self._send_json({"ok": True, "estop": BRIDGE.estop})
        elif path == "/api/auto_mode":
            try:
                ok, msg = BRIDGE.set_auto_mode(bool(body.get("enabled", False)))
                self._send_json(
                    {"ok": ok, "auto_mode": BRIDGE.auto_mode, "message": msg}
                )
            except Exception as e:
                self._send_json({"ok": False, "message": str(e)}, status=500)
        elif path == "/api/human_guard":
            ok, msg = BRIDGE.set_human_guard(bool(body.get("enabled", True)))
            self._send_json(
                {"ok": ok, "enabled": BRIDGE.human_guard_enabled, "message": msg}
            )
        elif path == "/api/speak":
            text = body.get("text", "Excuse me, please step aside.")
            ok, msg = BRIDGE.speak(text, force=True)
            self._send_json({"ok": ok, "message": msg})
        elif path == "/api/relocalize":
            ok, msg = BRIDGE.trigger_relocalize()
            self._send_json({"ok": ok, "message": msg})
        elif path == "/api/set_pose":
            ok, msg = BRIDGE.set_initial_pose(
                body.get("x", 0.0), body.get("y", 0.0), body.get("yaw", 0.0)
            )
            self._send_json({"ok": ok, "message": msg})
        elif path == "/api/reset_map":
            try:
                ok, msg = BRIDGE.reset_map()
                self._send_json({"ok": ok, "message": msg})
            except Exception as e:
                self._send_json({"ok": False, "message": str(e)}, status=500)
        elif path == "/api/save_map":
            out_path = os.path.expanduser("~/my_map")
            try:
                proc = subprocess.Popen(
                    ["rosrun", "map_server", "map_saver", "-f", out_path],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                )
                out, err = proc.communicate()
                if proc.returncode == 0:
                    self._send_json(
                        {"ok": True, "message": "Saved to ~/my_map.pgm & .yaml"}
                    )
                else:
                    self._send_json(
                        {
                            "ok": False,
                            "message": (err or out).decode("utf-8", "ignore"),
                        },
                        status=500,
                    )
            except Exception as e:
                self._send_json({"ok": False, "message": str(e)}, status=500)
        else:
            self._send_json({"error": "Not found"}, status=404)


def main():
    global BRIDGE
    rospy.init_node("jetauto_web_dashboard", anonymous=False)
    BRIDGE = JetAutoBridge()

    server = ThreadingHTTPServer(("0.0.0.0", PORT), DashboardHandler)
    server_thread = threading.Thread(target=server.serve_forever)
    server_thread.daemon = True
    server_thread.start()

    rospy.loginfo("==========================================")
    rospy.loginfo("JetAuto Live Web Dashboard running!")
    rospy.loginfo("Open on your Mac: http://192.168.149.1:%d", PORT)
    rospy.loginfo("==========================================")

    try:
        rospy.spin()
    finally:
        BRIDGE.set_estop(True)
        server.shutdown()


if __name__ == "__main__":
    main()
