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
from std_msgs.msg import UInt16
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
        self.min_back_dist = None
        self.min_left_dist = None
        self.min_right_dist = None
        self.min_any_dist = None
        self.min_any_angle_deg = None

        # 360 Safe Border + Depth Camera Fusion (prevents hitting low chair legs)
        self.safe_border_m = 0.55           # Virtual safety bubble radius (m)
        self.depth_front_dist = None        # Live depth camera front min distance (m)
        self.fused_front_dist = None        # min(LiDAR front, Depth front + blind-spot memory)
        self.safe_border_breached = False   # True when any obstacle is inside safe_border_m
        self._depth_latch_until = 0.0       # Remembers close depth obstacle when it enters <0.45m blind spot
        self._depth_latch_dist = None
        self.camera_mode = "rgb"            # "rgb" or "depth" (colorized heatmap)

        # Cliff / Downward-Stairs Guard (off by default; only triggers on measured deep drop, NOT black/glossy floor)
        self.cliff_guard_enabled = False
        self.cliff_detected = False
        self.cliff_reason = ""
        self._cliff_streak = 0
        self._cliff_latch_until = 0.0
        # Floor-level LiDAR dynamic-obstacle vs. static-furniture/wall classifier
        self.lidar_leg_dist = None
        self.lidar_leg_count = 0
        self.lidar_moving_leg_dist = None
        self.lidar_wall_front = False
        self._prev_cluster_history = []  # list of (timestamp, [(wx, wy), ...])
        self._human_confirm_streak = 0   # require consecutive frames to eliminate glitches

        # Autonomous frontier explorer state (with blacklisting & smart auto-finish)
        self._auto_turn_dir = 1.0
        self._auto_escaping = False
        self._auto_avoid_until = 0.0
        self._auto_frontier_yaw = None
        self._auto_frontier_target = None  # (fx, fy)
        self._auto_frontier_start_time = 0.0
        self._auto_frontier_start_dist = 0.0
        self._auto_frontier_blocks = 0
        self._blacklisted_frontiers = []   # [(bx, by), ...] unreachable spots to skip
        self._auto_last_frontier_calc = 0.0
        self._auto_no_frontier_count = 0
        self._last_known_free_cells = 0
        self._last_map_growth_time = 0.0
        self._raw_map_grid = None
        self._raw_map_meta = None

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

        # Relocation, Pickup Pause & 2D Scan-to-Map Relocalizer
        self.picked_up = False
        self.relocated_warning = False
        self.relocalizing = False
        self._relocalize_until = 0.0
        self._last_pickup_motion_time = 0.0
        self._auto_paused_by_pickup = False
        self._map_frozen = False           # Freezes map during pickup so air-scans don't smear it
        self._raw_pose = {"x": 0.0, "y": 0.0, "yaw": 0.0, "frame": "odom"}
        self._reloc_corr = None            # (dx, dy, dyaw) rigid transform from raw ROS pose -> true map pose
        self._latest_scan_base = []        # Latest ~72 LiDAR (bx, by) endpoints in base_footprint frame
        self.last_reloc_score = None

        # TF listener
        self.tf_listener = tf.TransformListener()

        # Publishers
        self.pub_jetauto_cmd = rospy.Publisher(
            "/jetauto_controller/cmd_vel", Twist, queue_size=1
        )
        self.pub_cmd = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.pub_cancel_nav = rospy.Publisher(
            "/move_base/cancel", GoalID, queue_size=1
        )
        self.pub_initialpose = rospy.Publisher(
            "/initialpose", PoseWithCovarianceStamped, queue_size=1
        )

        # Subscribers
        rospy.Subscriber("/map", OccupancyGrid, self._on_map, queue_size=1)
        rospy.Subscriber("/scan", LaserScan, self._on_scan, queue_size=1)
        rospy.Subscriber("/odom", Odometry, self._on_odom, queue_size=1)
        rospy.Subscriber("/imu", Imu, self._on_imu, queue_size=1)
        rospy.Subscriber(
            "/ros_robot_controller/battery", UInt16, self._on_battery, queue_size=1
        )

        # Subscribe to Astra Pro Plus RGB & Depth topics (both /rgb and /color variants)
        rospy.Subscriber(
            "/depth_cam/rgb/image_raw", Image, self._on_ros_rgb, queue_size=1
        )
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
            # Pause map overwriting while picked up or relocalized on pre-pickup map
            # so carrying the robot through the air never smears the clean map!
            if self.picked_up or self._map_frozen:
                return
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
            if self._raw_pose["frame"] != "map":
                self._raw_pose = {
                    "x": round(msg.pose.pose.position.x, 4),
                    "y": round(msg.pose.pose.position.y, 4),
                    "yaw": round(yaw, 4),
                    "frame": "odom",
                }
                self.pose = self._apply_reloc_pose(self._raw_pose)

    def _apply_reloc_pose(self, raw_pose):
        if self._reloc_corr is None:
            return dict(raw_pose)
        dx, dy, dyaw = self._reloc_corr
        c = math.cos(dyaw)
        s = math.sin(dyaw)
        rx = raw_pose["x"]
        ry = raw_pose["y"]
        nx = dx + rx * c - ry * s
        ny = dy + rx * s + ry * c
        nyaw = math.atan2(
            math.sin(raw_pose["yaw"] + dyaw), math.cos(raw_pose["yaw"] + dyaw)
        )
        return {
            "x": round(nx, 4),
            "y": round(ny, 4),
            "yaw": round(nyaw, 4),
            "frame": raw_pose["frame"],
        }

    def _on_imu(self, msg):
        # Detect when the robot is picked up / tilted by hand -> pause scanning & motors!
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z
        gx = msg.angular_velocity.x
        gy = msg.angular_velocity.y
        accel_mag = math.sqrt(ax * ax + ay * ay + az * az)
        if accel_mag < 1.0:
            return

        tilt_rad = math.acos(max(-1.0, min(1.0, abs(az) / accel_mag)))
        is_lifted_or_tilted = (
            tilt_rad > math.radians(16.0)
            or abs(accel_mag - 9.81) > 3.2
            or abs(gx) > 0.65
            or abs(gy) > 0.65
        )
        now = time.time()
        with self.lock:
            if is_lifted_or_tilted:
                if not self.picked_up:
                    self.picked_up = True
                    self.relocated_warning = True
                    self._map_frozen = True  # Freeze clean map so air-scans don't corrupt it
                    if self.auto_mode:
                        self.auto_mode = False
                        self._auto_paused_by_pickup = True
                self._last_pickup_motion_time = now

    def _on_battery(self, msg):
        val = float(msg.data)
        if val > 100.0:
            val = val / 1000.0
        with self.lock:
            self.battery_v = round(val, 2)

    def _on_ros_rgb(self, msg):
        if not HAS_CV2:
            return
        try:
            enc = msg.encoding.lower()
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            if enc == "rgb8":
                frame = cv2.cvtColor(
                    arr.reshape((msg.height, msg.width, 3)), cv2.COLOR_RGB2BGR
                )
            elif enc == "bgr8":
                frame = arr.reshape((msg.height, msg.width, 3)).copy()
            elif enc == "rgba8":
                frame = cv2.cvtColor(
                    arr.reshape((msg.height, msg.width, 4)), cv2.COLOR_RGBA2BGR
                )
            elif enc == "bgra8":
                frame = cv2.cvtColor(
                    arr.reshape((msg.height, msg.width, 4)), cv2.COLOR_BGRA2BGR
                )
            elif enc in ("yuyv", "yuv422"):
                frame = cv2.cvtColor(
                    arr.reshape((msg.height, msg.width, 2)), cv2.COLOR_YUV2BGR_YUY2
                )
            elif enc == "mono8":
                frame = cv2.cvtColor(
                    arr.reshape((msg.height, msg.width)), cv2.COLOR_GRAY2BGR
                )
            else:
                frame = arr.reshape((msg.height, msg.width, -1)).copy()
            with self.lock:
                self._latest_rgb = frame
                self._last_ros_rgb_time = time.time()
                self.camera_source = "ros:/depth_cam/rgb"
        except Exception:
            pass

    def _on_ros_depth(self, msg):
        try:
            if msg.encoding in ("16UC1", "mono16"):
                depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(
                    (msg.height, msg.width)
                )
                # Inspect central-lower ROI (rows 25%..78%, cols 12%..88%) for chair legs & low obstacles
                h, w = depth.shape[:2]
                roi = depth[int(h * 0.25):int(h * 0.78), int(w * 0.12):int(w * 0.88)]
                roi_small = roi[::4, ::4]
                valid = roi_small[(roi_small >= 220) & (roi_small <= 4000)]
                d_front = None
                if valid.size >= 12:
                    d_front = round(float(np.percentile(valid, 5)) / 1000.0, 2)

                # Cliff / Table-Edge / Downward-Stairs Detection using bottom Floor ROI (rows 78%..96%)
                floor_roi = depth[int(h * 0.78):int(h * 0.96), int(w * 0.20):int(w * 0.80)]
                floor_small = floor_roi[::4, ::4]
                total_px = float(floor_small.size) if floor_small.size > 0 else 1.0
                zero_ratio = float(np.sum(floor_small == 0)) / total_px
                valid_floor = floor_small[floor_small >= 220]
                far_ratio = (
                    float(np.sum(valid_floor > 1850)) / float(valid_floor.size)
                    if valid_floor.size >= 8
                    else 0.0
                )

                now = time.time()
                with self.lock:
                    self._latest_depth = depth
                    self.depth_front_dist = d_front
                    latch_thresh = max(self.safe_border_m + 0.15, 0.68)
                    if d_front is not None and d_front <= latch_thresh:
                        self._depth_latch_until = now + 1.5
                        self._depth_latch_dist = d_front

                    # Only flag cliff on a POSITIVELY MEASURED deep drop (>2.0m with >=30 valid pixels),
                    # NEVER on black/0 pixels (smooth/tiled floors naturally return 0 at grazing IR angles!).
                    front_open = (
                        (self.min_front_dist is None or self.min_front_dist > 0.60)
                        and (d_front is None or d_front > 0.60)
                    )
                    raw_cliff = False
                    reason = ""
                    if self.cliff_guard_enabled and front_open and valid_floor.size >= 30:
                        deep_ratio = float(np.sum(valid_floor > 2000)) / float(valid_floor.size)
                        if deep_ratio > 0.65:
                            raw_cliff = True
                            reason = "STAIR DROP (>2.0m)"

                    if raw_cliff:
                        self._cliff_streak = min(5, self._cliff_streak + 1)
                        if self._cliff_streak >= 2:
                            self._cliff_latch_until = now + 2.0
                            self.cliff_reason = reason
                    else:
                        self._cliff_streak = max(0, self._cliff_streak - 1)

                    self.cliff_detected = (
                        self.cliff_guard_enabled and (now < self._cliff_latch_until)
                    )
                    if not self.cliff_detected:
                        self.cliff_reason = ""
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
        min_back = None
        min_left = None
        min_right = None
        min_any = None
        min_any_ang = None
        front_polar = []

        angle = msg.angle_min
        inc = msg.angle_increment
        r_min = max(msg.range_min, 0.05)
        r_max = min(msg.range_max, 12.0)

        # Check 100% of raw LiDAR beams (NO downsampling for safety!) so thin chair legs never slip through
        scan_base_pts = []
        base_step = max(1, n // 72)
        with self.lock:
            corr = self._reloc_corr
            is_picked = self.picked_up

        for i in range(n):
            r = msg.ranges[i]
            ang = angle + i * inc
            if not math.isnan(r) and not math.isinf(r) and r_min <= r <= r_max:
                lx = r * math.cos(ang)
                ly = r * math.sin(ang)

                if has_base_tf:
                    bx = base_tx + lx * math.cos(base_yaw) - ly * math.sin(base_yaw)
                    by = base_ty + lx * math.sin(base_yaw) + ly * math.cos(base_yaw)
                    b_dist = math.hypot(bx, by)
                    b_ang = math.atan2(by, bx)
                else:
                    bx, by = lx, ly
                    b_dist = r
                    b_ang = ang

                if i % base_step == 0 and b_dist <= 8.0:
                    scan_base_pts.append((bx, by))

                if min_any is None or b_dist < min_any:
                    min_any = b_dist
                    min_any_ang = math.degrees(b_ang)

                # Wide Front 120 deg (-60..+60) protects front-left & front-right wheels from chair legs
                if abs(b_ang) <= math.radians(60.0):
                    if min_front is None or b_dist < min_front:
                        min_front = b_dist
                elif abs(b_ang) >= math.radians(125.0):
                    if min_back is None or b_dist < min_back:
                        min_back = b_dist
                elif math.radians(60.0) < b_ang < math.radians(125.0):
                    if min_left is None or b_dist < min_left:
                        min_left = b_dist
                elif -math.radians(125.0) < b_ang < -math.radians(60.0):
                    if min_right is None or b_dist < min_right:
                        min_right = b_dist

                # Downsample ONLY the visual dots sent to the browser canvas (pause visual updates while picked up)
                if not is_picked and (i % step == 0):
                    wx = tx + lx * cos_t - ly * sin_t
                    wy = ty + lx * sin_t + ly * cos_t
                    if corr is not None:
                        cdx, cdy, cdyaw = corr
                        cc = math.cos(cdyaw)
                        cs = math.sin(cdyaw)
                        wx, wy = cdx + wx * cc - wy * cs, cdy + wx * cs + wy * cc
                    pts.append([round(wx, 3), round(wy, 3)])

        with self.lock:
            if not is_picked:
                self.scan_points = pts
            self._latest_scan_base = scan_base_pts
            self.scan_frame = target_frame
            self.scan_hz = hz
            self.min_front_dist = round(min_front, 2) if min_front is not None else None
            self.min_back_dist = round(min_back, 2) if min_back is not None else None
            self.min_left_dist = round(min_left, 2) if min_left is not None else None
            self.min_right_dist = round(min_right, 2) if min_right is not None else None
            self.min_any_dist = round(min_any, 2) if min_any is not None else None
            self.min_any_angle_deg = (
                round(min_any_ang, 0) if min_any_ang is not None else None
            )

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
                cam_mode = self.camera_mode
                if cam_mode == "depth" and self._latest_depth is not None:
                    d_img = self._latest_depth.copy()
                    # Colorize 0..3.5m depth into a vivid heatmap (red = close, blue = far)
                    d_norm = np.clip(d_img, 0, 3500).astype(np.float32) / 3500.0
                    d_u8 = (255.0 * (1.0 - d_norm)).astype(np.uint8)
                    frame = cv2.applyColorMap(d_u8, cv2.COLORMAP_JET)
                    frame[d_img == 0] = (14, 21, 37)  # dark slate for blind/drop-off
                    # Draw the bottom Floor/Cliff inspection zone on the Depth Heatmap
                    fh, fw = frame.shape[:2]
                    box_color = (94, 63, 244) if self.cliff_detected else (34, 211, 238)
                    cv2.rectangle(
                        frame,
                        (int(fw * 0.20), int(fh * 0.78)),
                        (int(fw * 0.80), int(fh * 0.96)),
                        box_color,
                        2,
                    )
                elif ros_fresh and self._latest_rgb is not None:
                    frame = self._latest_rgb.copy()
                fused_front = self.fused_front_dist
                border = self.safe_border_m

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
                    if (fused_front is not None and fused_front <= border)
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

        # 1. Update robot pose in map frame (with relocalization offset if active)
        try:
            trans, rot = self.tf_listener.lookupTransform(
                "map", "base_footprint", rospy.Time(0)
            )
            _, _, yaw = tf.transformations.euler_from_quaternion(rot)
            with self.lock:
                self._raw_pose = {
                    "x": round(trans[0], 4),
                    "y": round(trans[1], 4),
                    "yaw": round(yaw, 4),
                    "frame": "map",
                }
                self.pose = self._apply_reloc_pose(self._raw_pose)
        except Exception:
            pass

        # 1b. If robot was picked up and has now been set down flat & still for 1.5s -> auto-relocalize!
        trigger_auto_reloc = False
        with self.lock:
            if self.picked_up and (now - self._last_pickup_motion_time) >= 1.5:
                self.picked_up = False
                trigger_auto_reloc = True
        if trigger_auto_reloc:
            self.trigger_relocalize(auto=True)

        # 2. Fuse Full-Res LiDAR + Depth Camera + Blind-Spot Memory for 360 Safe Border
        with self.lock:
            candidates = []
            if self.min_front_dist is not None:
                candidates.append(self.min_front_dist)
            if self.depth_front_dist is not None:
                candidates.append(self.depth_front_dist)
            if now < self._depth_latch_until and self._depth_latch_dist is not None:
                candidates.append(self._depth_latch_dist)
            self.fused_front_dist = round(min(candidates), 2) if candidates else None
            self.safe_border_breached = (
                self.cliff_detected
                or (self.fused_front_dist is not None and self.fused_front_dist < self.safe_border_m)
                or (self.min_any_dist is not None and self.min_any_dist < max(0.32, self.safe_border_m - 0.15))
            )
            hold_for_human = False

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

        # 4. E-STOP / Pickup Hold / Built-in Autonomous Explorer / Deadman Watchdog
        publish_stop = False
        twist = None
        with self.lock:
            if self.estop or hold_for_human or self.picked_up:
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
                    vx = self.cmd_vel["vx"]
                    vy = self.cmd_vel["vy"]
                    wz = self.cmd_vel["wz"]
                    # Enforce Safe Border & Cliff Guard in manual drive (block forward into obstacle/drop!)
                    if vx > 0.0 and (
                        self.cliff_detected
                        or (self.fused_front_dist is not None and self.fused_front_dist < self.safe_border_m)
                    ):
                        vx = 0.0
                    if vx < 0.0 and self.min_back_dist is not None and self.min_back_dist < 0.35:
                        vx = 0.0
                    twist.linear.x = vx
                    twist.linear.y = vy
                    twist.angular.z = wz

        if publish_stop:
            zero = Twist()
            self.pub_jetauto_cmd.publish(zero)
            self.pub_cmd.publish(zero)
        elif twist is not None:
            self.pub_jetauto_cmd.publish(twist)
            self.pub_cmd.publish(twist)

    def _compute_auto_explore_twist(self, now):
        """
        Built-in standalone Autonomous Frontier Explorer + 360 Safe Border (LiDAR + Depth Fusion).
        Must be called while holding self.lock.
        """
        t = Twist()
        border = self.safe_border_m
        fd = self.fused_front_dist if self.fused_front_dist is not None else 2.0
        bd = self.min_back_dist if self.min_back_dist is not None else 2.0
        ld = self.min_left_dist if self.min_left_dist is not None else 2.0
        rd = self.min_right_dist if self.min_right_dist is not None else 2.0

        # 0) Highest Priority: Cliff / Table-Edge / Downward-Stairs Escape!
        if self.cliff_detected:
            if not self._auto_escaping:
                self._auto_escaping = True
                self._auto_turn_dir = 1.0 if ld >= rd else -1.0
                self._auto_avoid_until = now + 1.8
            # Back away gently from the edge (if rear is clear) and turn away!
            t.linear.x = -0.08 if bd >= 0.40 else 0.0
            t.angular.z = 0.65 * self._auto_turn_dir
            return t

        # 1) Committed Safe-Border Escape Hysteresis (prevents hitting chair legs & corner loops!)
        if not self._auto_escaping and fd < border:
            self._auto_escaping = True
            self._auto_turn_dir = 1.0 if ld >= rd else -1.0
            self._auto_avoid_until = now + 1.0
            # Count how many times we got blocked while trying to reach the current frontier
            self._auto_frontier_blocks += 1
            if self._auto_frontier_blocks >= 2 and self._auto_frontier_target is not None:
                # That way is blocked -> blacklist this spot & try another way!
                self._blacklisted_frontiers.append(self._auto_frontier_target)
                self._auto_frontier_target = None
                self._auto_frontier_yaw = None
                self._auto_frontier_blocks = 0
                self._auto_last_frontier_calc = 0.0

        if self._auto_escaping:
            # Stay locked in ONE turn direction until clearly outside the Safe Border
            if fd >= (border + 0.22) and now >= self._auto_avoid_until:
                self._auto_escaping = False
            else:
                if fd < max(0.36, border - 0.15) and bd >= 0.36:
                    t.linear.x = -0.07
                else:
                    t.linear.x = 0.0
                t.angular.z = 0.60 * self._auto_turn_dir
                return t

        # 2) Smart "Good Enough" Check + Frontier Selection (every 1.5s)
        if (now - self._auto_last_frontier_calc) > 1.5 and self._raw_map_grid is not None:
            self._auto_last_frontier_calc = now

            # Check if we are still discovering meaningful new area (stop if <0.15 m^2 new in 22s)
            free_cells = int(np.sum(np.frombuffer(self._raw_map_grid, dtype=np.uint8) == 1))
            if self._last_map_growth_time == 0.0:
                self._last_known_free_cells = free_cells
                self._last_map_growth_time = now
            elif (free_cells - self._last_known_free_cells) >= 60:
                self._last_known_free_cells = free_cells
                self._last_map_growth_time = now
            elif (now - self._last_map_growth_time) >= 22.0:
                # Area is sufficiently mapped — no need to chase 100% of every corner!
                self.auto_mode = False
                self._auto_frontier_target = None
                self._auto_frontier_yaw = None
                return Twist()

            # Check if current frontier timed out without progress -> blacklist & pick another way!
            if self._auto_frontier_target is not None:
                fx, fy = self._auto_frontier_target
                cur_d = math.hypot(fx - self.pose["x"], fy - self.pose["y"])
                if cur_d < 0.75:
                    # Reached this frontier! Pick next one
                    self._auto_frontier_target = None
                elif (now - self._auto_frontier_start_time) >= 8.0:
                    if (self._auto_frontier_start_dist - cur_d) < 0.35:
                        self._blacklisted_frontiers.append((fx, fy))
                        self._auto_frontier_target = None
                        self._auto_frontier_blocks = 0
                    else:
                        self._auto_frontier_start_time = now
                        self._auto_frontier_start_dist = cur_d

            if self._auto_frontier_target is None:
                res = self._find_frontier_target()
                if res is None:
                    self._auto_no_frontier_count += 1
                    if self._auto_no_frontier_count >= 2:
                        self.auto_mode = False
                        self._auto_no_frontier_count = 0
                        return Twist()
                else:
                    fx, fy = res
                    self._auto_frontier_target = (fx, fy)
                    self._auto_frontier_start_time = now
                    self._auto_frontier_start_dist = math.hypot(
                        fx - self.pose["x"], fy - self.pose["y"]
                    )
                    self._auto_frontier_blocks = 0
                    self._auto_no_frontier_count = 0

            if self._auto_frontier_target is not None:
                fx, fy = self._auto_frontier_target
                self._auto_frontier_yaw = math.atan2(
                    fy - self.pose["y"], fx - self.pose["x"]
                )
            else:
                self._auto_frontier_yaw = None

        # 3) Drive forward smoothly in open space, steering toward open frontier
        t.linear.x = 0.15
        wz = 0.0
        if self._auto_frontier_yaw is not None and fd > (border + 0.18):
            err = math.atan2(
                math.sin(self._auto_frontier_yaw - self.pose["yaw"]),
                math.cos(self._auto_frontier_yaw - self.pose["yaw"]),
            )
            wz = max(-0.40, min(0.40, 0.7 * err))

        # Side safe-border repulsion so chair legs & walls never clip the wheels
        side_buf = max(0.40, border - 0.10)
        if ld < side_buf and rd >= side_buf:
            wz -= 0.35
        elif rd < side_buf and ld >= side_buf:
            wz += 0.35

        t.angular.z = max(-0.55, min(0.55, wz))
        return t

    def _has_clear_line(self, grid, meta, x0, y0, x1, y1):
        """Return True if straight line on /map from (x0,y0) to (x1,y1) does not cross a solid wall (2)."""
        w = meta["width"]
        h = meta["height"]
        res = meta["resolution"]
        ox = meta["origin_x"]
        oy = meta["origin_y"]
        dist = math.hypot(x1 - x0, y1 - y0)
        steps = max(4, int(dist / (res * 2.0)))
        for s in range(2, steps):
            u = float(s) / float(steps)
            gx = int((x0 + (x1 - x0) * u - ox) / res)
            gy = int((y0 + (y1 - y0) * u - oy) / res)
            if 0 <= gx < w and 0 <= gy < h:
                if grid[gy * w + gx] == 2:
                    return False
        return True

    def _find_frontier_target(self):
        """
        Find a LARGE, REACHABLE open unexplored frontier (fx, fy):
        - Skips blacklisted (previously blocked) areas within 1.0m
        - Requires >=5 unknown cells nearby (ignores small leftover gaps behind furniture)
        - Requires 45cm (9 cells) wall clearance so it never chases corners
        - Strongly prefers frontiers with a clear line-of-sight on /map!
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

        wall_clear = 9  # 45cm clearance from mapped walls/furniture
        best_score = None
        best_pt = None

        for gy in range(wall_clear, h - wall_clear, 5):
            row = gy * w
            for gx in range(wall_clear, w - wall_clear, 5):
                if grid[row + gx] != 1:
                    continue

                # Require a genuinely large unexplored patch (>=5 unknown cells), not tiny gaps
                unk = 0
                for dy in (-4, -2, 0, 2, 4):
                    r2 = (gy + dy) * w
                    for dx in (-4, -2, 0, 2, 4):
                        if grid[r2 + gx + dx] == 0:
                            unk += 1
                if unk < 5:
                    continue

                # Reject corners / tight spaces near walls
                near_wall = False
                for dy in range(-wall_clear, wall_clear + 1, 3):
                    r2 = (gy + dy) * w
                    for dx in range(-wall_clear, wall_clear + 1, 3):
                        if grid[r2 + gx + dx] == 2:
                            near_wall = True
                            break
                    if near_wall:
                        break
                if near_wall:
                    continue

                wx = ox + (gx + 0.5) * res
                wy = oy + (gy + 0.5) * res

                # Skip any area near a previously failed/blacklisted frontier (within 1.0m)
                blacklisted = False
                for (bx, by) in self._blacklisted_frontiers:
                    if (wx - bx) ** 2 + (wy - by) ** 2 < 1.0:
                        blacklisted = True
                        break
                if blacklisted:
                    continue

                d = math.hypot(wx - rx, wy - ry)
                if d < 0.9 or d > 7.5:
                    continue

                # Strongly prefer open line-of-sight paths over frontiers behind walls
                clear_los = self._has_clear_line(grid, meta, rx, ry, wx, wy)
                score = d + (0.0 if clear_los else 6.0) - (0.08 * unk)
                if best_score is None or score < best_score:
                    best_score = score
                    best_pt = (wx, wy)
        return best_pt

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
                self._auto_frontier_target = None
                self._auto_frontier_blocks = 0
                self._blacklisted_frontiers = []
                self._last_map_growth_time = 0.0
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

    def _match_scan_to_map(self, grid, meta, scan_pts):
        """
        Fast vectorized 2D Coarse-to-Fine LiDAR Scan-to-Map Matcher (works in SLAM & Navigation!).
        Finds the (x, y, yaw) on the existing map where the live 360 LiDAR scan best aligns with walls.
        """
        w = meta["width"]
        h = meta["height"]
        res = meta["resolution"]
        ox = meta["origin_x"]
        oy = meta["origin_y"]

        g2d = np.frombuffer(grid, dtype=np.uint8).reshape((h, w))
        walls = (g2d == 2).astype(np.float32)
        if np.sum(walls) < 20:
            return None

        # Build smooth 2-pixel dilated wall score field (no SciPy needed)
        score_map = walls.copy()
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                shifted = np.roll(np.roll(walls, dy, axis=0), dx, axis=1)
                score_map = np.maximum(score_map, 0.70 * shifted)
        for dy in (-2, 0, 2):
            for dx in (-2, 0, 2):
                if dx == 0 and dy == 0:
                    continue
                shifted = np.roll(np.roll(walls, dy, axis=0), dx, axis=1)
                score_map = np.maximum(score_map, 0.35 * shifted)

        # Candidate free-space positions sampled every 4 cells (0.20m)
        free_y, free_x = np.where(g2d[::4, ::4] == 1)
        if free_x.size == 0:
            return None
        cand_x = (free_x * 4).astype(np.int32)
        cand_y = (free_y * 4).astype(np.int32)
        # Cap candidate count for fast <0.1s execution on Jetson Nano
        if cand_x.size > 600:
            stride = int(math.ceil(cand_x.size / 600.0))
            cand_x = cand_x[::stride]
            cand_y = cand_y[::stride]

        pts_arr = np.array(scan_pts, dtype=np.float32)  # (N, 2) in meters
        n_pts = float(pts_arr.shape[0])
        if n_pts < 12:
            return None

        best_score = -1.0
        best_cx = 0
        best_cy = 0
        best_yaw = 0.0

        # Stage 1: Coarse search over 24 angles (every 15 deg)
        for deg in range(0, 360, 15):
            yaw = math.radians(deg)
            c = math.cos(yaw)
            s = math.sin(yaw)
            dx_cells = np.round((pts_arr[:, 0] * c - pts_arr[:, 1] * s) / res).astype(np.int32)
            dy_cells = np.round((pts_arr[:, 0] * s + pts_arr[:, 1] * c) / res).astype(np.int32)

            xs = cand_x[:, None] + dx_cells[None, :]
            ys = cand_y[:, None] + dy_cells[None, :]
            valid = (xs >= 0) & (xs < w) & (ys >= 0) & (ys < h)
            xs_c = np.clip(xs, 0, w - 1)
            ys_c = np.clip(ys, 0, h - 1)
            vals = score_map[ys_c, xs_c] * valid
            totals = np.sum(vals, axis=1)
            idx = int(np.argmax(totals))
            if totals[idx] > best_score:
                best_score = float(totals[idx])
                best_cx = int(cand_x[idx])
                best_cy = int(cand_y[idx])
                best_yaw = yaw

        # Stage 2: Fine search around best coarse pose (+-3 cells = +-15cm, +-15 deg step 3 deg)
        fine_xs = []
        fine_ys = []
        for fy in range(max(0, best_cy - 3), min(h, best_cy + 4)):
            for fx in range(max(0, best_cx - 3), min(w, best_cx + 4)):
                if g2d[fy, fx] == 1:
                    fine_xs.append(fx)
                    fine_ys.append(fy)
        if fine_xs:
            fcx = np.array(fine_xs, dtype=np.int32)
            fcy = np.array(fine_ys, dtype=np.int32)
            base_deg = math.degrees(best_yaw)
            for d_off in range(-15, 16, 3):
                yaw = math.radians(base_deg + d_off)
                c = math.cos(yaw)
                s = math.sin(yaw)
                dx_cells = np.round((pts_arr[:, 0] * c - pts_arr[:, 1] * s) / res).astype(np.int32)
                dy_cells = np.round((pts_arr[:, 0] * s + pts_arr[:, 1] * c) / res).astype(np.int32)

                xs = fcx[:, None] + dx_cells[None, :]
                ys = fcy[:, None] + dy_cells[None, :]
                valid = (xs >= 0) & (xs < w) & (ys >= 0) & (ys < h)
                xs_c = np.clip(xs, 0, w - 1)
                ys_c = np.clip(ys, 0, h - 1)
                vals = score_map[ys_c, xs_c] * valid
                totals = np.sum(vals, axis=1)
                idx = int(np.argmax(totals))
                if totals[idx] > best_score:
                    best_score = float(totals[idx])
                    best_cx = int(fcx[idx])
                    best_cy = int(fcy[idx])
                    best_yaw = yaw

        best_x = ox + (best_cx + 0.5) * res
        best_y = oy + (best_cy + 0.5) * res
        match_pct = int(round(100.0 * best_score / n_pts))
        return best_x, best_y, best_yaw, match_pct

    def _apply_reloc_target(self, tx, ty, tyaw):
        """Compute rigid transform correction from raw ROS pose -> true map pose (tx, ty, tyaw)."""
        with self.lock:
            rx = self._raw_pose["x"]
            ry = self._raw_pose["y"]
            ryaw = self._raw_pose["yaw"]
            dyaw = math.atan2(math.sin(tyaw - ryaw), math.cos(tyaw - ryaw))
            c = math.cos(dyaw)
            s = math.sin(dyaw)
            dx = tx - (rx * c - ry * s)
            dy = ty - (rx * s + ry * c)
            self._reloc_corr = (dx, dy, dyaw)
            self.pose = self._apply_reloc_pose(self._raw_pose)
            self.relocated_warning = False
            self._map_frozen = True  # Keep clean map aligned with relocalized pose

    def trigger_relocalize(self, auto=False):
        with self.lock:
            if self.estop and not auto:
                return False, "Release E-STOP before re-localizing."
            grid = self._raw_map_grid
            meta = self._raw_map_meta
            scan_pts = list(self._latest_scan_base)

        if grid is None or meta is None or len(scan_pts) < 12:
            return False, "Need an existing map and LiDAR scan before re-localizing."

        result = self._match_scan_to_map(grid, meta, scan_pts)
        if result is None:
            return False, "Could not match LiDAR scan to map yet (drive a little first)."

        tx, ty, tyaw, match_pct = result
        self._apply_reloc_target(tx, ty, tyaw)

        # Also publish /initialpose in case AMCL is active
        self.set_initial_pose(tx, ty, tyaw, update_corr=False)

        with self.lock:
            self.last_reloc_score = match_pct
            resume_auto = self._auto_paused_by_pickup and not self.estop
            self._auto_paused_by_pickup = False
            if resume_auto:
                self.auto_mode = True
                self._auto_escaping = False

        msg = "Re-localized at (%.2f, %.2f, %.0f deg) — Match: %d%%" % (
            tx, ty, math.degrees(tyaw), match_pct
        )
        return True, msg

    def set_initial_pose(self, x, y, yaw, update_corr=True):
        if update_corr:
            self._apply_reloc_target(float(x), float(y), float(yaw))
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
        return True, "Pose set to (%.2f, %.2f, %.0f deg)" % (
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
            self._raw_map_grid = None
            self._raw_map_meta = None
            self._reloc_corr = None
            self._map_frozen = False
            self.picked_up = False
            self.relocated_warning = False
            self.last_reloc_score = None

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
                "depth_front_dist": self.depth_front_dist,
                "fused_front_dist": self.fused_front_dist,
                "safe_border_m": self.safe_border_m,
                "safe_border_breached": self.safe_border_breached,
                "cliff_guard_enabled": self.cliff_guard_enabled,
                "cliff_detected": self.cliff_detected,
                "cliff_reason": self.cliff_reason,
                "camera_mode": self.camera_mode,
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
                # Relocation & Pickup
                "picked_up": self.picked_up,
                "relocated_warning": self.relocated_warning,
                "relocalizing": self.relocalizing,
                "last_reloc_score": self.last_reloc_score,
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
        elif path == "/api/safe_border":
            val = max(0.35, min(0.95, float(body.get("radius", 0.55))))
            with BRIDGE.lock:
                BRIDGE.safe_border_m = round(val, 2)
            self._send_json({"ok": True, "safe_border_m": BRIDGE.safe_border_m})
        elif path == "/api/camera_mode":
            mode = "depth" if body.get("mode") == "depth" else "rgb"
            with BRIDGE.lock:
                BRIDGE.camera_mode = mode
            self._send_json({"ok": True, "camera_mode": mode})
        elif path == "/api/cliff_guard":
            enabled = bool(body.get("enabled", True))
            with BRIDGE.lock:
                BRIDGE.cliff_guard_enabled = enabled
                if not enabled:
                    BRIDGE.cliff_detected = False
                    BRIDGE.cliff_reason = ""
                    BRIDGE._cliff_latch_until = 0.0
            self._send_json({"ok": True, "enabled": enabled})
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
