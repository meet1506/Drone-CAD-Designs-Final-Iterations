#!/usr/bin/env python3
"""
Unified live sensor dashboard + guided takeoff/search/land console.
Left panel: sensor health/warnings. Right panel: live sensor data + takeoff status.

Keys:
  t  guided takeoff
  s  search pattern, auto-transitions to align + land on marker detection
  p  align over marker, descend, realign, plain LAND
  l  plain LAND mode
  m  hands-off auto mission (arm, GUIDED, takeoff, then search/align/land)
  a  abort and hold position in GUIDED
  q  quit
"""

import curses
import threading
import time
import math
import os
import csv
import sys
import subprocess
import textwrap
from collections import deque
from pymavlink import mavutil

try:
    import cv2
    import numpy as np
    CV2_AVAILABLE = True
except ImportError:
    CV2_AVAILABLE = False

# Tunable config (camera offsets, gains, tolerances, safety limits) — see config.py
from config import *  # noqa: F401,F403

SCRIPT_NAME = os.path.splitext(os.path.basename(__file__))[0]
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))


def find_fc_port():
    """Return the first serial port that answers a MAVLink heartbeat within
    4s. Checks /dev/ttyACM* (STM32 USB VCP) before /dev/ttyUSB*."""
    import serial.tools.list_ports

    candidates = []
    for p in serial.tools.list_ports.comports():
        port = p.device
        if 'ttyACM' in port or 'ttyUSB' in port:
            candidates.append(port)

    candidates.sort(key=lambda x: (0 if 'ACM' in x else 1, x))

    for port in candidates:
        try:
            conn = mavutil.mavlink_connection(port, baud=BAUD)
            hb = conn.wait_heartbeat(timeout=4)
            if hb:
                conn.close()
                return port
        except Exception:
            pass

    return None


def _safe_send(context, fn, *args, **kwargs):
    """Runs a MAVLink send call, logging+swallowing exceptions (e.g. a
    dropped serial link) instead of crashing the calling thread."""
    try:
        fn(*args, **kwargs)
        return True
    except Exception as e:
        log_takeoff(f"ERROR: {context} send failed: {e}")
        return False


# ── SYS_STATUS sensor health bitmask (ArduPilot) ─────────────────────────────
SENSOR_BITS = [
    (0x00000001, 'Gyro (ICM42688P)'),
    (0x00000002, 'Accelerometer'),
    (0x00000004, 'Compass / Mag'),
    (0x00000008, 'Barometer'),
    (0x00000010, 'Diff. Pressure'),
    (0x00000020, 'GPS'),
    (0x00000040, 'Optical Flow'),
    (0x00000080, 'Vision Position'),
    (0x00000100, 'Laser/Sonar Alt'),
    (0x00000200, 'External Ground Truth'),
    (0x00000400, 'Motor Outputs'),
    (0x00000800, 'RC Receiver'),
    (0x00001000, 'Gyro 2'),
    (0x00002000, 'Accel 2'),
    (0x00004000, 'Compass 2'),
    (0x20000000, 'Battery Monitor'),
]

GPS_FIX = {
    0: 'No GPS',
    1: 'No Fix',
    2: '2D Fix',
    3: '3D Fix',
    4: 'DGPS',
    5: 'RTK Float',
    6: 'RTK Fixed',
}

# ── Shared state (written by MAVLink thread + takeoff thread, read by UI) ────
state = {
    'connected': False,
    'armed': False,
    'mode': 'UNKNOWN',
    # IMU
    'ax': 0.0, 'ay': 0.0, 'az': 0.0,
    'gx': 0.0, 'gy': 0.0, 'gz': 0.0,
    'mx': 0.0, 'my': 0.0, 'mz': 0.0,
    # AHRS / Attitude
    'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0,
    'roll_rate': 0.0, 'pitch_rate': 0.0, 'yaw_rate': 0.0,
    # Barometer
    'baro_press': 0.0, 'baro_temp': 0.0, 'baro_alt': 0.0,
    # GPS
    'gps_fix': 0, 'gps_lat': 0.0, 'gps_lon': 0.0,
    'gps_alt': 0.0, 'gps_sats': 0, 'gps_hdop': 99.9, 'gps_spd': 0.0,
    # EKF
    'ekf_flags': 0, 'ekf_vel_var': 0.0,
    'ekf_ph_var': 0.0, 'ekf_pv_var': 0.0,
    # Optical flow
    'flow_x': 0.0, 'flow_y': 0.0,
    'flow_vx': 0.0, 'flow_vy': 0.0,
    'flow_qual': 0, 'flow_gnd': 0.0,
    # Rangefinder
    'rng_dist': 0.0, 'rng_qual': 0,
    # Battery / current sensor
    'batt_v': 0.0, 'batt_a': 0.0, 'batt_pct': 0,
    # RC receiver
    'rc': [0] * 16,
    # Vibration
    'vib_x': 0.0, 'vib_y': 0.0, 'vib_z': 0.0,
    'clip0': 0, 'clip1': 0, 'clip2': 0,
    # SYS_STATUS masks
    'sens_present': 0, 'sens_enabled': 0, 'sens_health': 0,
    # Local position (EKF output)
    'lpos_x': 0.0, 'lpos_y': 0.0, 'lpos_z': 0.0,
    'lvel_x': 0.0, 'lvel_y': 0.0, 'lvel_z': 0.0,
    # Last commanded GUIDED position setpoint (local-NED); None until first sent
    'target_x': None, 'target_y': None, 'target_alt': None,
    # Takeoff point (local-NED) — geofence anchor for send_position_target()
    'origin_x': None, 'origin_y': None,
    # Last-received timestamps (0 = never)
    'ts_imu': 0.0, 'ts_att': 0.0, 'ts_baro': 0.0,
    'ts_gps': 0.0, 'ts_ekf': 0.0, 'ts_flow': 0.0,
    'ts_rng': 0.0, 'ts_batt': 0.0, 'ts_rc': 0.0,
    # Takeoff / land sequence status
    'takeoff_active': False,
    'land_active': False,
    'flight_active': False,  # True from execute_takeoff() until disarm — gates
                              # camera_aruco_thread's training capture

    'takeoff_status': 'Idle — press [t] to trigger takeoff, [l] to land',
    'takeoff_log': [],
    'abort_requested': False,
    'param_wp_acc': None,           # m/s² (WP_ACC on 4.6+ firmware)
    'param_wp_acc_z': None,         # m/s² (WP_ACC_Z)
    'param_wp_spd': None,           # m/s (WP_SPD)
    'param_wpnav_accel': None,      # cm/s² (legacy WPNAV_ACCEL)
    'param_wpnav_accel_z': None,    # cm/s² (legacy WPNAV_ACCEL_Z)
    'param_wpnav_speed': None,      # cm/s (legacy WPNAV_SPEED)
    'param_wp_yaw_behavior': None,  # confirmed by FC via PARAM_VALUE echo
    'param_confirm': {},            # generic PARAM_VALUE echo cache
    'pattern_active': False,
    'capture_run_dir': None,  # this flight's captures/<run>/ folder, set by
                                # camera_aruco_thread -- read by
                                # spawn_post_landing_report() once LAND mode
                                # is confirmed active (not touchdown)
    # Marker alignment — camera + ArUco detection
    'cam_connected': False,
    'marker_visible': False,
    'marker_fwd_m': 0.0,     # marker offset, +forward of vehicle center (m)
    'marker_right_m': 0.0,   # marker offset, +right of vehicle center (m)
    'marker_dist_m': 0.0,    # approx camera→marker distance (m)
    'ts_marker': 0.0,
    # World-frame (local-NED) marker position, updated by camera_aruco_thread()
    # on every detection — lets any flight phase fly to the last known marker
    # position without needing a fresh detection. Reset by
    # set_local_ekf_origin() each flight since the local frame is redefined then.
    'last_marker_x': None, 'last_marker_y': None, 'last_marker_ts': 0.0,
    # Origin marker (ArUco ORIGIN_MARKER_ID, fixed at the lift-off spot) —
    # same shape as marker_visible/marker_fwd_m/etc, read by
    # nudge_over_origin_marker()'s post-takeoff re-center pass.
    'origin_marker_visible': False,
    'origin_marker_fwd_m': 0.0,
    'origin_marker_right_m': 0.0,
    'origin_marker_dist_m': 0.0,
    'ts_origin_marker': 0.0,
    'preland_active': False,   # align-over-marker-then-land sequence running
    'abort_active': False,     # abort_hold() running — gates repeated [a] presses
    'auto_active': False,      # [M] auto mission running
    'z_drift_since': None,     # time.time() rng/lpos_z gap first exceeded
                                # Z_DRIFT_ABORT_M; None while within tolerance
    'drift_land_active': False,  # drift_land() running — latched until the
                                  # next try_start_sequence() clears it
}

lock = threading.Lock()
master_holder = {'master': None}      # shared connection, set once by mavlink_thread


# ── MAVLink receive thread ────────────────────────────────────────────────────
def mavlink_thread():
    try:
        port = find_fc_port()
        if port is None:
            with lock:
                state['mode'] = 'ERR: no FC found on any ttyACM/ttyUSB port'
            return
        with lock:
            state['mode'] = f'Connecting → {port}'

        master = mavutil.mavlink_connection(port, baud=BAUD)
        master.wait_heartbeat(timeout=12)
        master_holder['master'] = master

        with lock:
            state['connected'] = True
            state['mode'] = f'OK  ({port})'

        # ask FC to stream everything at 10 Hz
        master.mav.request_data_stream_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
    except Exception as e:
        with lock:
            state['connected'] = False
            state['mode'] = f'ERR: {e}'
        return

    consecutive_errors = 0
    while True:
        # per-message try/except so one bad message can't kill the connection
        try:
            msg = master.recv_match(blocking=True, timeout=1.0)
            if not msg:
                continue
            t = msg.get_type()
            now = time.time()

            with lock:
                if t == 'HEARTBEAT':
                    new_armed = bool(
                        msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    if state['armed'] and not new_armed:
                        state['flight_active'] = False  # disarmed — flight over
                    state['armed'] = new_armed
                    state['mode'] = mavutil.mode_string_v10(msg)

                elif t == 'RAW_IMU':
                    state['ax'] = msg.xacc / 1000.0
                    state['ay'] = msg.yacc / 1000.0
                    state['az'] = msg.zacc / 1000.0
                    state['gx'] = msg.xgyro / 1000.0
                    state['gy'] = msg.ygyro / 1000.0
                    state['gz'] = msg.zgyro / 1000.0
                    state['mx'] = msg.xmag
                    state['my'] = msg.ymag
                    state['mz'] = msg.zmag
                    state['ts_imu'] = now

                elif t == 'ATTITUDE':
                    state['roll'] = math.degrees(msg.roll)
                    state['pitch'] = math.degrees(msg.pitch)
                    state['yaw'] = math.degrees(msg.yaw)
                    state['roll_rate'] = math.degrees(msg.rollspeed)
                    state['pitch_rate'] = math.degrees(msg.pitchspeed)
                    state['yaw_rate'] = math.degrees(msg.yawspeed)
                    state['ts_att'] = now

                elif t == 'SCALED_PRESSURE':
                    state['baro_press'] = msg.press_abs
                    state['baro_temp'] = msg.temperature / 100.0
                    state['ts_baro'] = now

                elif t == 'VFR_HUD':
                    state['baro_alt'] = msg.alt

                elif t == 'GPS_RAW_INT':
                    state['gps_fix'] = msg.fix_type
                    state['gps_lat'] = msg.lat / 1e7
                    state['gps_lon'] = msg.lon / 1e7
                    state['gps_alt'] = msg.alt / 1000.0
                    state['gps_sats'] = msg.satellites_visible
                    state['gps_hdop'] = msg.eph / 100.0
                    state['gps_spd'] = msg.vel / 100.0
                    state['ts_gps'] = now

                elif t == 'EKF_STATUS_REPORT':
                    state['ekf_flags'] = msg.flags
                    state['ekf_vel_var'] = msg.velocity_variance
                    state['ekf_ph_var'] = msg.pos_horiz_variance
                    state['ekf_pv_var'] = msg.pos_vert_variance
                    state['ts_ekf'] = now

                elif t == 'OPTICAL_FLOW':
                    state['flow_x'] = msg.flow_x
                    state['flow_y'] = msg.flow_y
                    state['flow_vx'] = msg.flow_comp_m_x
                    state['flow_vy'] = msg.flow_comp_m_y
                    state['flow_qual'] = msg.quality
                    state['flow_gnd'] = msg.ground_distance
                    state['ts_flow'] = now

                elif t == 'DISTANCE_SENSOR':
                    state['rng_dist'] = msg.current_distance / 100.0
                    state['rng_qual'] = getattr(msg, 'signal_quality', 0)
                    state['ts_rng'] = now

                elif t == 'BATTERY_STATUS':
                    if msg.voltages and msg.voltages[0] != 65535:
                        state['batt_v'] = msg.voltages[0] / 1000.0
                    if msg.current_battery != -1:
                        state['batt_a'] = msg.current_battery / 100.0
                    state['batt_pct'] = msg.battery_remaining
                    state['ts_batt'] = now

                elif t == 'RC_CHANNELS_RAW':
                    ch = [msg.chan1_raw, msg.chan2_raw, msg.chan3_raw, msg.chan4_raw,
                          msg.chan5_raw, msg.chan6_raw, msg.chan7_raw, msg.chan8_raw]
                    state['rc'][:8] = ch
                    state['ts_rc'] = now

                elif t == 'RC_CHANNELS':
                    state['rc'] = [
                        msg.chan1_raw, msg.chan2_raw, msg.chan3_raw, msg.chan4_raw,
                        msg.chan5_raw, msg.chan6_raw, msg.chan7_raw, msg.chan8_raw,
                        msg.chan9_raw, msg.chan10_raw, msg.chan11_raw, msg.chan12_raw,
                        msg.chan13_raw, msg.chan14_raw, msg.chan15_raw, msg.chan16_raw,
                    ]
                    state['ts_rc'] = now

                elif t == 'VIBRATION':
                    state['vib_x'] = msg.vibration_x
                    state['vib_y'] = msg.vibration_y
                    state['vib_z'] = msg.vibration_z
                    state['clip0'] = msg.clipping_0
                    state['clip1'] = msg.clipping_1
                    state['clip2'] = msg.clipping_2

                elif t == 'SYS_STATUS':
                    state['sens_present'] = msg.onboard_control_sensors_present
                    state['sens_enabled'] = msg.onboard_control_sensors_enabled
                    state['sens_health'] = msg.onboard_control_sensors_health

                elif t == 'LOCAL_POSITION_NED':
                    state['lpos_x'] = msg.x
                    state['lpos_y'] = msg.y
                    state['lpos_z'] = -msg.z
                    state['lvel_x'] = msg.vx
                    state['lvel_y'] = msg.vy
                    state['lvel_z'] = -msg.vz

                elif t == 'PARAM_VALUE':
                    pid = msg.param_id.rstrip('\x00') if isinstance(msg.param_id, str) \
                        else msg.param_id.decode('utf-8', 'ignore').rstrip('\x00')
                    state['param_confirm'][pid] = msg.param_value
                    if pid == 'WP_ACC':
                        state['param_wp_acc'] = msg.param_value
                    elif pid == 'WP_ACC_Z':
                        state['param_wp_acc_z'] = msg.param_value
                    elif pid == 'WP_SPD':
                        state['param_wp_spd'] = msg.param_value
                    elif pid == 'WPNAV_ACCEL':
                        state['param_wpnav_accel'] = msg.param_value
                    elif pid == 'WPNAV_ACCEL_Z':
                        state['param_wpnav_accel_z'] = msg.param_value
                    elif pid == 'WPNAV_SPEED':
                        state['param_wpnav_speed'] = msg.param_value
                    elif pid == 'WP_YAW_BEHAVIOR':
                        state['param_wp_yaw_behavior'] = msg.param_value

            consecutive_errors = 0
        except Exception as e:
            consecutive_errors += 1
            if consecutive_errors <= 3 or consecutive_errors % 50 == 0:
                log_takeoff(f"WARNING: MAVLink receive error (x{consecutive_errors}): {e}")
            time.sleep(0.2)


# ── Marker alignment: camera + ArUco detection thread ────────────────────────
def load_camera_calibration(path=CAMERA_CALIB_PATH):
    """Loads K/dist coeffs from an offline calibration file; falls back to
    rough fixed-FOV intrinsics if missing or if 'brio' was chosen at startup.
    Returns (camera_matrix, dist_coeffs, is_fisheye). The gc2093 calibration
    is a fisheye model (4-element D, cv2.fisheye.calibrate) — NOT compatible
    with solvePnP's Brown-Conrady distortion handling, so
    estimate_marker_pose() undistorts points via cv2.fisheye.undistortPoints
    first when is_fisheye is set."""
    if not USE_NEW_CAM_CALIBRATION:
        log_takeoff("Camera source: Brio 100 selected at startup — "
                    "skipping gc2093 calibration, using rough fallback intrinsics.")
    elif os.path.exists(path):
        try:
            data = np.load(path)
            is_fisheye = bool(data['is_fisheye']) if 'is_fisheye' in data.files else False
            log_takeoff(f"Loaded camera calibration from {path}"
                        f"{' (fisheye model)' if is_fisheye else ''}.")
            return data['camera_matrix'], data['dist_coeffs'], is_fisheye
        except Exception as e:
            log_takeoff(f"WARNING: failed to load {path} ({e}) — using rough fallback intrinsics.")
    else:
        log_takeoff(f"WARNING: {path} not found — using rough fallback camera "
                    f"intrinsics (marker distance will be approximate).")
    # Rough fallback: ~78° diagonal FOV webcam scaled to capture resolution.
    # Good enough to align over the marker — replace with a real calibration
    # file before trusting the reported marker distance.
    focal_px = CAM_FRAME_W * 0.9
    camera_matrix = np.array([[focal_px, 0, CAM_FRAME_W / 2.0],
                               [0, focal_px, CAM_FRAME_H / 2.0],
                               [0, 0, 1]], dtype=np.float64)
    dist_coeffs = np.zeros((5, 1))
    return camera_matrix, dist_coeffs, False


def rotate_to_camera_los(tvec):
    """Converts an OpenCV camera-frame tvec (x=right, y=down, z=out-of-lens)
    into the marker's offset relative to the CAMERA: rotates by
    CAMERA_MOUNT_YAW_DEG, then negates right (bench-confirmed: the
    un-flipped value came out backwards for a marker to the drone's
    physical right). Not yet shifted for camera mount position — see
    camera_to_body_offset()."""
    x_cam, y_cam, z_cam = tvec
    yaw = math.radians(CAMERA_MOUNT_YAW_DEG)
    x_rot = x_cam * math.cos(yaw) - y_cam * math.sin(yaw)
    y_rot = x_cam * math.sin(yaw) + y_cam * math.cos(yaw)
    right_from_cam = -x_rot
    fwd_from_cam = y_rot
    return fwd_from_cam, right_from_cam, float(z_cam)


def camera_to_body_offset(tvec):
    """Shifts rotate_to_camera_los()'s camera-relative offset by the
    camera's mount position (CAMERA_OFFSET_FWD_M/RIGHT_M, since it's
    mounted at the rear, not the center) to get the marker's offset
    relative to the VEHICLE's center:
        fwd   → +forward of the drone
        right → +right of the drone
        dist  → camera→marker distance (≈ altitude above it, not adjusted
                 for the small mount offset)
    This is what align_over_marker() flies to — MEASURE and set the offset
    constants before trusting alignment in flight."""
    fwd_from_cam, right_from_cam, dist = rotate_to_camera_los(tvec)
    # marker_rel_center = camera_position_rel_center + marker_rel_camera
    body_fwd = fwd_from_cam + CAMERA_OFFSET_FWD_M
    body_right = right_from_cam + CAMERA_OFFSET_RIGHT_M
    return body_fwd, body_right, dist


def estimate_marker_pose(marker_corners, camera_matrix, dist_coeffs, is_fisheye=False):
    """solvePnP-based replacement for cv2.aruco.estimatePoseSingleMarkers
    (removed in recent OpenCV). Returns tvec as (x, y, z) in the same
    camera-frame convention (x=right, y=down, z=out-of-lens).
    is_fisheye=True undistorts the corners first via
    cv2.fisheye.undistortPoints and solves with zero distortion — the
    fisheye D isn't the Brown-Conrady form solvePnP expects."""
    half = ARUCO_MARKER_SIZE_M / 2.0
    # Object points in the marker's own frame, ordered to match the corner
    # order OpenCV's detectMarkers returns: TL, TR, BR, BL.
    obj_points = np.array([
        [-half,  half, 0],
        [ half,  half, 0],
        [ half, -half, 0],
        [-half, -half, 0],
    ], dtype=np.float32)
    img_points = marker_corners.reshape(4, 2).astype(np.float32)

    if is_fisheye:
        pts = img_points.reshape(-1, 1, 2)
        undistorted = cv2.fisheye.undistortPoints(pts, camera_matrix, dist_coeffs, P=camera_matrix)
        img_points = undistorted.reshape(4, 2).astype(np.float32)
        dist_coeffs = np.zeros((5, 1))

    ok, rvec, tvec = cv2.solvePnP(
        obj_points, img_points, camera_matrix, dist_coeffs,
        flags=cv2.SOLVEPNP_IPPE_SQUARE)  # built for planar square markers
    if not ok:
        return (0.0, 0.0, 0.0)
    return tuple(tvec.flatten())


def camera_aruco_thread():
    """Always-on thread: grabs frames from the Logitech Brio, looks for the
    landing marker (LANDING_MARKER_ID), and publishes its body-frame offset
    into shared state. align_over_marker() only reads that state."""
    if not CV2_AVAILABLE:
        with lock:
            state['cam_connected'] = False
        log_takeoff("ERROR: opencv (cv2) not installed — alignment camera disabled.")
        return

    if CAMERA_OFFSET_FWD_M == 0.0 and CAMERA_OFFSET_RIGHT_M == 0.0:
        log_takeoff("WARNING: CAMERA_OFFSET_FWD_M/RIGHT_M are still 0.0 — measure the "
                    "Brio's mount offset from vehicle CG and set them, or precision "
                    "landing will center the CAMERA over the marker, not the vehicle.")

    try:
        camera_matrix, dist_coeffs, is_fisheye = load_camera_calibration()

        cap = cv2.VideoCapture(CAMERA_INDEX)
        if not cap.isOpened():
            with lock:
                state['cam_connected'] = False
            log_takeoff(f"ERROR: could not open camera index {CAMERA_INDEX} (Logitech Brio 100).")
            return

        # MJPG must be requested before resolution — most UVC webcams
        # (Brio included) fall back to low-res YUYV otherwise.
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAM_FRAME_W)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_FRAME_H)

        actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        if (actual_w, actual_h) != (CAM_FRAME_W, CAM_FRAME_H):
            log_takeoff(f"WARNING: camera gave {actual_w}x{actual_h}, not the requested "
                        f"{CAM_FRAME_W}x{CAM_FRAME_H} — the fallback camera_matrix in "
                        f"load_camera_calibration() assumes CAM_FRAME_W/H and will be wrong "
                        f"if these don't match; update the constants or supply a real "
                        f"{CAMERA_CALIB_PATH}.")

        with lock:
            state['cam_connected'] = True

        # Precompute the fisheye undistort map once (cv2.remap is cheap per
        # frame; initUndistortRectifyMap is not — must not run in the 30fps
        # loop below). Only needed for the gc2093's 144° fisheye calibration:
        # at that FOV, raw distortion curves a marker's edges enough that
        # detectMarkers() silently fails (bench-confirmed 2026-08-21). The
        # rough-fallback intrinsics path doesn't need this — solvePnP already
        # accounts for its (narrower) distortion.
        undistort_map1 = undistort_map2 = None
        if is_fisheye:
            undistort_map1, undistort_map2 = cv2.fisheye.initUndistortRectifyMap(
                camera_matrix, dist_coeffs, np.eye(3), camera_matrix,
                (actual_w, actual_h), cv2.CV_16SC2)
            log_takeoff("Fisheye undistort map ready — detection will run on "
                        "undistorted frames.")

        # Support both the new ArucoDetector class (cv2 >= 4.7) and the
        # older functional API, since Pi images vary in OpenCV version.
        # Checked with hasattr() rather than try/except AttributeError:
        # some Pi OpenCV builds have neither ArucoDetector nor
        # Dictionary_get, and a blind except-and-retry there just trades
        # one AttributeError for a more confusing one from the fallback.
        detector = None
        aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ARUCO_DICTIONARY))
        if hasattr(cv2.aruco, 'ArucoDetector'):
            aruco_params = cv2.aruco.DetectorParameters()
            detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
        elif hasattr(cv2.aruco, 'DetectorParameters_create'):
            aruco_params = cv2.aruco.DetectorParameters_create()
        else:
            raise RuntimeError(
                f"cv2.aruco (OpenCV {cv2.__version__}) has neither 'ArucoDetector' "
                f"nor 'DetectorParameters_create' — unsupported OpenCV/aruco build.")
    except Exception as e:
        with lock:
            state['cam_connected'] = False
        log_takeoff(f"ERROR: camera/ArUco setup failed: {e}")
        return

    consecutive_errors = 0
    capture_run_dir = None
    manifest_path = None
    last_capture_t = 0.0
    capture_count = 0
    try:
        while True:
            # per-frame try/except so one bad frame doesn't take the camera offline
            try:
                ok, frame = cap.read()
                if not ok:
                    time.sleep(0.05)
                    continue

                # Sampled immediately after the frame grab, before the
                # undistort/detectMarkers work below, so the pose written to
                # manifest.csv for a training-capture frame reflects this
                # instant rather than however long detection took on this
                # loop iteration -- that gap was enough to visibly offset the
                # AR-grid pad box from the marker in ar_probe_batch_process.py
                # during active motion (nudges/search legs), even though the
                # frame itself was captured here.
                with lock:
                    cap_px, cap_py, cap_pz = state['lpos_x'], state['lpos_y'], state['lpos_z']
                    cap_roll, cap_pitch, cap_yaw = state['roll'], state['pitch'], state['yaw']
                    cap_pattern_active = state['pattern_active']

                # Detect on the undistorted frame when available; training
                # captures below still save the original raw frame.
                if undistort_map1 is not None:
                    det_frame = cv2.remap(frame, undistort_map1, undistort_map2,
                                           interpolation=cv2.INTER_LINEAR)
                else:
                    det_frame = frame

                gray = cv2.cvtColor(det_frame, cv2.COLOR_BGR2GRAY)
                if detector is not None:
                    corners, ids, _ = detector.detectMarkers(gray)
                else:
                    corners, ids, _ = cv2.aruco.detectMarkers(
                        gray, aruco_dict, parameters=aruco_params)

                now = time.time()
                found = False
                origin_found = False
                if ids is not None:
                    ids_flat = ids.flatten().tolist()
                    if LANDING_MARKER_ID in ids_flat:
                        idx = ids_flat.index(LANDING_MARKER_ID)
                        # Corners are already undistorted when undistort_map1
                        # is set — tell estimate_marker_pose() there's no
                        # further distortion to correct, or it'll double-apply.
                        if undistort_map1 is not None:
                            pose_dist_coeffs, pose_is_fisheye = np.zeros((5, 1)), False
                        else:
                            pose_dist_coeffs, pose_is_fisheye = dist_coeffs, is_fisheye
                        tvec = estimate_marker_pose(corners[idx], camera_matrix,
                                                     pose_dist_coeffs, pose_is_fisheye)
                        fwd, right, dist = camera_to_body_offset(tvec)
                        with lock:
                            state['marker_visible'] = True
                            state['marker_fwd_m'] = fwd
                            state['marker_right_m'] = right
                            state['marker_dist_m'] = dist
                            state['ts_marker'] = now
                            # Stamp this sighting as a world-frame (local-NED)
                            # point using the vehicle's position/yaw right now,
                            # so any function can fly to it without a fresh detection.
                            cx, cy = state['lpos_x'], state['lpos_y']
                            yaw = math.radians(state['yaw'])
                            north, east = body_offset_to_ned(fwd, right, yaw)
                            state['last_marker_x'] = cx + north
                            state['last_marker_y'] = cy + east
                            state['last_marker_ts'] = now
                        found = True

                    if ORIGIN_MARKER_ID in ids_flat:
                        idx = ids_flat.index(ORIGIN_MARKER_ID)
                        # Same undistorted-corners caveat as the landing-marker
                        # branch above.
                        if undistort_map1 is not None:
                            pose_dist_coeffs, pose_is_fisheye = np.zeros((5, 1)), False
                        else:
                            pose_dist_coeffs, pose_is_fisheye = dist_coeffs, is_fisheye
                        tvec = estimate_marker_pose(corners[idx], camera_matrix,
                                                     pose_dist_coeffs, pose_is_fisheye)
                        fwd, right, dist = camera_to_body_offset(tvec)
                        with lock:
                            state['origin_marker_visible'] = True
                            state['origin_marker_fwd_m'] = fwd
                            state['origin_marker_right_m'] = right
                            state['origin_marker_dist_m'] = dist
                            state['ts_origin_marker'] = now
                        origin_found = True

                if not found:
                    with lock:
                        if now - state['ts_marker'] > MARKER_LOST_TIMEOUT:
                            state['marker_visible'] = False

                if not origin_found:
                    with lock:
                        if now - state['ts_origin_marker'] > MARKER_LOST_TIMEOUT:
                            state['origin_marker_visible'] = False

                if TRAINING_CAPTURE_ENABLED:
                    with lock:
                        flight_active = state['flight_active']
                    if flight_active:
                        if capture_run_dir is None:
                            capture_run_dir = os.path.join(TRAINING_CAPTURE_DIR, time.strftime('%Y%m%d_%H%M%S'))
                            os.makedirs(capture_run_dir, exist_ok=True)
                            capture_count = 0
                            with lock:
                                state['capture_run_dir'] = capture_run_dir
                            log_takeoff(f"Training capture: saving frames to {capture_run_dir}/ for this flight.")
                            # roll_deg/pitch_deg added for ar_probe_batch_process.py's grid
                            # reprojection (needs full attitude, not just yaw) -- this now
                            # diverges from write_scan_manifest()'s narrower (file,x,y,z,yaw_deg)
                            # shape in the sibling script. phase added for
                            # ar_probe_batch_process.py's --search-only filter.
                            manifest_path = os.path.join(capture_run_dir, 'manifest.csv')
                            with open(manifest_path, 'w', newline='') as f:
                                csv.writer(f).writerow(
                                    ['file', 'x', 'y', 'z', 'roll_deg', 'pitch_deg', 'yaw_deg', 'phase'])
                        if now - last_capture_t >= TRAINING_CAPTURE_INTERVAL:
                            capture_count += 1
                            fname_only = f'frame_{capture_count:05d}_{time.strftime("%H%M%S")}.jpg'
                            fname = os.path.join(capture_run_dir, fname_only)
                            cv2.imwrite(fname, frame)
                            phase = 'search' if cap_pattern_active else 'other'
                            with open(manifest_path, 'a', newline='') as f:
                                csv.writer(f).writerow(
                                    [fname_only, f'{cap_px:.3f}', f'{cap_py:.3f}', f'{cap_pz:.3f}',
                                     f'{cap_roll:.2f}', f'{cap_pitch:.2f}', f'{cap_yaw:.2f}', phase])
                            last_capture_t = now
                    else:
                        capture_run_dir = None  # next flight starts a fresh timestamped folder

                consecutive_errors = 0
                time.sleep(0.03)  # ~30 fps cap
            except Exception as e:
                consecutive_errors += 1
                if consecutive_errors <= 3 or consecutive_errors % 50 == 0:
                    log_takeoff(f"WARNING: camera frame processing error "
                                f"(x{consecutive_errors}): {e}")
                time.sleep(0.05)
    finally:
        with lock:
            state['cam_connected'] = False
        cap.release()


# ── Mid-flight logging to disk — event log + telemetry CSV under log/ ───────
# One timestamped file pair per run so a flight can be replayed after the
# fact, not just watched live in the curses UI.
_event_log_file = None
_telemetry_writer = None
_telemetry_log_file = None
_last_telemetry_log_t = 0.0

TELEMETRY_FIELDS = [
    't', 'mode', 'armed', 'takeoff_active', 'pattern_active', 'land_active', 'preland_active',
    'lpos_x', 'lpos_y', 'lpos_z', 'lvel_x', 'lvel_y', 'lvel_z',
    'roll', 'pitch', 'yaw', 'rng_dist', 'flow_qual',
    'marker_visible', 'marker_fwd_m', 'marker_right_m', 'marker_dist_m',
    'target_x', 'target_y', 'target_alt',
    'takeoff_status',
]


def start_logging():
    """Opens log/<timestamp>_events.log and _telemetry.csv for this run.
    Degrades gracefully (no disk logs) if the log directory isn't writable."""
    global _event_log_file, _telemetry_log_file, _telemetry_writer
    stamp = time.strftime('%Y%m%d_%H%M%S')
    try:
        os.makedirs(LOG_DIR, exist_ok=True)
        _event_log_file = open(os.path.join(LOG_DIR, f'{stamp}_{SCRIPT_NAME}_events.log'), 'a', buffering=1)
        _telemetry_log_file = open(os.path.join(LOG_DIR, f'{stamp}_{SCRIPT_NAME}_telemetry.csv'), 'a', newline='')
        _telemetry_writer = csv.writer(_telemetry_log_file)
        _telemetry_writer.writerow(TELEMETRY_FIELDS)
        _telemetry_log_file.flush()
    except Exception as e:
        print(f'WARNING: could not open log files in {LOG_DIR}/ ({e}) — '
              f'continuing without disk logging.')
        _event_log_file = None
        _telemetry_log_file = None
        _telemetry_writer = None
    return stamp


def log_telemetry_row(s, now):
    """Called from the UI loop (~10 Hz), throttled to TELEMETRY_LOG_HZ.
    Logs continuously (not just during a scripted sequence) so tools like
    drone_visualizer.py can tail position/velocity during manual hover too."""
    global _last_telemetry_log_t
    if _telemetry_writer is None:
        return
    if now - _last_telemetry_log_t < 1.0 / TELEMETRY_LOG_HZ:
        return
    _last_telemetry_log_t = now
    try:
        tx = f'{s["target_x"]:.3f}' if s['target_x'] is not None else ''
        ty = f'{s["target_y"]:.3f}' if s['target_y'] is not None else ''
        talt = f'{s["target_alt"]:.3f}' if s['target_alt'] is not None else ''
        _telemetry_writer.writerow([
            f'{now:.2f}', s['mode'], int(s['armed']),
            int(s['takeoff_active']), int(s['pattern_active']), int(s['land_active']), int(s['preland_active']),
            f'{s["lpos_x"]:.3f}', f'{s["lpos_y"]:.3f}', f'{s["lpos_z"]:.3f}',
            f'{s["lvel_x"]:.3f}', f'{s["lvel_y"]:.3f}', f'{s["lvel_z"]:.3f}',
            f'{s["roll"]:.2f}', f'{s["pitch"]:.2f}', f'{s["yaw"]:.2f}',
            f'{s["rng_dist"]:.3f}', s['flow_qual'],
            int(s['marker_visible']), f'{s["marker_fwd_m"]:.3f}', f'{s["marker_right_m"]:.3f}',
            f'{s["marker_dist_m"]:.3f}', tx, ty, talt, s['takeoff_status'],
        ])
        _telemetry_log_file.flush()
    except Exception as e:
        log_takeoff(f"WARNING: telemetry CSV write failed: {e}")


def stop_logging():
    if _event_log_file:
        _event_log_file.close()
    if _telemetry_log_file:
        _telemetry_log_file.close()


# ── Takeoff status logging (feeds the UI instead of print()) ────────────────
TAKEOFF_LOG_MAXLEN = 500  # generous history cap -- the LOG panel itself only
# ever renders however many of these fit on screen (see the render loop),
# so this just needs to be large enough that a fast burst of lines (e.g.
# every "Probe in X -> sector Y" line from a post-land ar_probe_batch_process
# run streaming in over a couple of redraw cycles) never gets evicted before
# the panel gets a chance to show it.


def log_takeoff(msg):
    with lock:
        state['takeoff_status'] = msg
        state['takeoff_log'].append(msg)
        state['takeoff_log'] = state['takeoff_log'][-TAKEOFF_LOG_MAXLEN:]
        if _event_log_file:
            try:
                _event_log_file.write(f'{time.strftime("%H:%M:%S")}  {msg}\n')
            except Exception:
                pass


# ── Abort / manual-mode helpers ──────────────────────────────────────────────
def in_manual_mode(mode=None):
    if mode is None:
        with lock:
            mode = state['mode']
    return mode in MANUAL_MODES


def mission_aborted():
    with lock:
        return state['abort_requested']


def clear_abort():
    with lock:
        state['abort_requested'] = False
        state['drift_land_active'] = False
        state['z_drift_since'] = None


def request_abort():
    with lock:
        state['abort_requested'] = True
    log_takeoff('ABORT requested — sequence will stop at its next check')


def ekf_position_healthy(max_pos_var=EKF_POS_VAR_ABORT, max_vel_var=EKF_VEL_VAR_ABORT):
    """False if EKF_STATUS_REPORT variance says the XY estimate (pure
    optical-flow dead reckoning, no GPS) is no longer trustworthy for
    closed-loop GUIDED moves. No report received yet is not itself a fault."""
    with lock:
        ts_ekf = state['ts_ekf']
        ph_var = state['ekf_ph_var']
        vel_var = state['ekf_vel_var']
    if ts_ekf == 0:
        return True, "no EKF status yet"
    if ph_var > max_pos_var:
        return False, f"EKF pos-horiz variance {ph_var:.2f} > {max_pos_var:.2f}"
    if vel_var > max_vel_var:
        return False, f"EKF vel variance {vel_var:.2f} > {max_vel_var:.2f}"
    return True, "ok"


def should_abort_for_safety():
    """Single abort gate for every sequence loop: pilot abort request,
    pilot took manual control, or EKF reporting an untrustworthy position."""
    if mission_aborted():
        return True
    if in_manual_mode():
        return True
    healthy, reason = ekf_position_healthy()
    if not healthy:
        log_takeoff(f"SAFETY ABORT: {reason} — holding/landing instead of "
                    f"trusting position")
        return True
    return False


def current_altitude():
    """Best available altitude: rangefinder > optical flow > baro."""
    with lock:
        rng, flow, baro = state['rng_dist'], state['flow_gnd'], state['baro_alt']
    if rng > 0.05:
        return rng
    if flow > 0.05:
        return flow
    return baro


def check_rangefinder_ekf_drift(s, master):
    """Called once per run_ui() tick. Tracks how long |rng_dist - lpos_z| has
    exceeded Z_DRIFT_ABORT_M and, once sustained past Z_DRIFT_ABORT_SEC,
    spawns drift_land() once per flight (latched via drift_land_active until
    the next try_start_sequence() clears it)."""
    if not s['armed'] or s['rng_dist'] <= 0.05 or s['drift_land_active']:
        with lock:
            state['z_drift_since'] = None
        return
    gap = abs(s['rng_dist'] - s['lpos_z'])
    if gap <= Z_DRIFT_ABORT_M:
        with lock:
            state['z_drift_since'] = None
        return
    now = time.time()
    with lock:
        since = state['z_drift_since']
        if since is None:
            state['z_drift_since'] = now
            since = now
        trigger = (now - since >= Z_DRIFT_ABORT_SEC) and not state['drift_land_active']
        if trigger:
            state['drift_land_active'] = True
    if trigger:
        log_takeoff(f"SAFETY ABORT: rangefinder/EKF altitude mismatch "
                    f"{gap:.2f} m (rng {s['rng_dist']:.2f} m vs EKF {s['lpos_z']:.2f} m) "
                    f"sustained {Z_DRIFT_ABORT_SEC:.0f}s — landing directly.")
        threading.Thread(target=drift_land, args=(master,), daemon=True).start()


def abort_hold(master):
    """[a]: stop the running sequence and hold position in GUIDED. Caller
    must set state['abort_active'] before spawning this, so a second [a]
    press can't start a competing hold attempt."""
    request_abort()
    try:
        with lock:
            armed = state['armed']
            mode = state['mode']
            cx, cy = state['lpos_x'], state['lpos_y']
        if armed and mode in AUTO_OK_MODES and not in_manual_mode(mode):
            alt = max(current_altitude(), 0.3)
            if force_guided_mode(master):
                send_position_target(master, cx, cy, alt)
                log_takeoff('Holding position in GUIDED — sequence aborted')
            else:
                log_takeoff('Abort could not confirm GUIDED — position not held')
    except Exception as e:
        log_takeoff(f"ERROR: abort/hold crashed: {e}")
    finally:
        with lock:
            state['abort_active'] = False


def drift_land(master):
    """Triggered by check_rangefinder_ekf_drift() when the EKF's fused Z has
    stopped tracking the raw rangefinder. GUIDED altitude hold depends on
    that same fused Z, so it can't be trusted either — go straight to LAND."""
    request_abort()
    try:
        force_land_mode(master)
    except Exception as e:
        log_takeoff(f"ERROR: drift-land crashed: {e}")


# ── Guided takeoff sequence (non-GPS: optical flow XY + rangefinder Z) ──────
def set_local_ekf_origin(master):
    # A marker position saved from a previous flight is in that flight's
    # local-NED frame, which is about to be redefined — clear it so it's
    # not treated as a real detection this flight.
    with lock:
        state['last_marker_x'] = None
        state['last_marker_y'] = None
        state['last_marker_ts'] = 0.0
        fx, sats, hdop = state['gps_fix'], state['gps_sats'], state['gps_hdop']

    # Same thresholds as the dashboard's GPS health check (fix >=3, sats >=6,
    # HDOP <=2.0). With a real fix this good, ArduPilot has already set its
    # own EKF origin from GPS (EK3_SRC1_POSXY=3) — sending our dummy
    # ORIGIN_LAT/LON here would be a no-op at best (origin only accepts once
    # per boot) and misleading at worst.
    if fx >= 3 and sats >= 6 and hdop <= 2.0:
        log_takeoff(f"Real GPS fix (type {fx}, {sats} sats, HDOP {hdop:.2f}) — "
                    f"skipping fake EKF origin, using ArduPilot's GPS-derived origin.")
        return

    log_takeoff("No usable GPS fix — setting local EKF origin (bypassing GPS)...")
    lat = int(ORIGIN_LAT * 1e7)
    lon = int(ORIGIN_LON * 1e7)
    for _ in range(3):
        _safe_send('gps_global_origin', master.mav.set_gps_global_origin_send,
                   master.target_system, lat, lon, 0, int(time.time() * 1e6))
        _safe_send('set_home', master.mav.command_long_send,
                   master.target_system, master.target_component,
                   mavutil.mavlink.MAV_CMD_DO_SET_HOME, 0,
                   1, 0, 0, 0, ORIGIN_LAT, ORIGIN_LON, 0)
        time.sleep(0.3)
    log_takeoff("EKF origin & home position set.")

    time.sleep(0.5)  # let a fresh LOCAL_POSITION_NED land after the origin-set
    with lock:
        x, y = state['lpos_x'], state['lpos_y']
    off = math.hypot(x, y)
    if off > ORIGIN_SANITY_MAX_M:
        log_takeoff(f"WARNING: position right after origin-set is ({x:.1f}, {y:.1f}) m "
                    f"— {off:.1f} m from the expected (0, 0). ArduPilot only accepts "
                    f"SET_GPS_GLOBAL_ORIGIN once per boot, so this almost always means "
                    f"the FC kept an origin from a previous, physically different "
                    f"takeoff spot. Position data (and anything derived from it) will "
                    f"be wrong until the flight controller is power-cycled.")


def force_mode(master, mode_name, timeout=8.0, success_msg=None, fail_msg=None):
    """Repeatedly requests mode_name via SET_MODE until HEARTBEAT confirms
    it, or timeout. Shared by force_guided_mode()/force_land_mode()."""
    log_takeoff(f"Requesting {mode_name} mode...")
    mode_id = master.mode_mapping().get(mode_name)
    if mode_id is None:
        log_takeoff(f"ERROR: could not resolve {mode_name} mode ID.")
        return False

    start = time.time()
    while time.time() - start < timeout:
        if in_manual_mode():
            with lock:
                mode = state['mode']
            log_takeoff(f"ABORT: pilot switched to manual ({mode}) — not forcing {mode_name}.")
            return False
        _safe_send('set_mode', master.mav.set_mode_send,
                   master.target_system,
                   mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                   mode_id)
        time.sleep(0.5)
        with lock:
            mode = state['mode']
        if mode == mode_name:
            log_takeoff(success_msg or f"{mode_name} mode active.")
            return True
        log_takeoff(f"Waiting for FC to accept {mode_name} (current: {mode})...")

    log_takeoff(fail_msg or f"ERROR: {mode_name} mode rejected.")
    return False


def force_guided_mode(master, timeout=8.0):
    return force_mode(master, "GUIDED", timeout,
                       success_msg="GUIDED mode active.",
                       fail_msg="ERROR: GUIDED mode rejected — check EKF/prearm.")


def force_arm(master, timeout=8.0):
    """Arms via MAV_CMD_COMPONENT_ARM_DISARM, confirmed only by the FC's own
    HEARTBEAT armed bit. Aborts immediately (no retry) if the pilot switches
    to manual, so it never fights the RC for arming authority."""
    log_takeoff("Requesting ARM...")
    start = time.time()
    while time.time() - start < timeout:
        if in_manual_mode():
            with lock:
                mode = state['mode']
            log_takeoff(f"ABORT: pilot switched to manual ({mode}) — not arming.")
            return False
        with lock:
            armed = state['armed']
        if armed:
            log_takeoff("Armed.")
            return True
        _safe_send('arm', master.mav.command_long_send,
                   master.target_system, master.target_component,
                   mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                   1, 0, 0, 0, 0, 0, 0)
        time.sleep(0.5)

    log_takeoff("ERROR: arm not confirmed — check PreArm messages in Mission Planner/QGC.")
    return False


def set_param(master, name, value, timeout=5.0, tol=0.05):
    """Send PARAM_SET and wait for PARAM_VALUE echo. Returns True if confirmed."""
    key = name.decode() if isinstance(name, bytes) else name
    with lock:
        state['param_confirm'].pop(key, None)
        if key == 'WP_ACC':
            state['param_wp_acc'] = None
        elif key == 'WP_ACC_Z':
            state['param_wp_acc_z'] = None
        elif key == 'WP_SPD':
            state['param_wp_spd'] = None
        elif key == 'WPNAV_ACCEL':
            state['param_wpnav_accel'] = None
        elif key == 'WPNAV_ACCEL_Z':
            state['param_wpnav_accel_z'] = None
        elif key == 'WPNAV_SPEED':
            state['param_wpnav_speed'] = None
        elif key == 'WP_YAW_BEHAVIOR':
            state['param_wp_yaw_behavior'] = None

    if not _safe_send(f'param_set {key}', master.mav.param_set_send,
                      master.target_system, master.target_component,
                      key.encode() if isinstance(key, str) else key,
                      float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32):
        return False

    attr = {
        'WP_ACC': 'param_wp_acc',
        'WP_ACC_Z': 'param_wp_acc_z',
        'WP_SPD': 'param_wp_spd',
        'WPNAV_ACCEL': 'param_wpnav_accel',
        'WPNAV_ACCEL_Z': 'param_wpnav_accel_z',
        'WPNAV_SPEED': 'param_wpnav_speed',
        'WP_YAW_BEHAVIOR': 'param_wp_yaw_behavior',
    }.get(key)

    start = time.time()
    while time.time() - start < timeout:
        with lock:
            if attr:
                confirmed = state[attr]
            else:
                confirmed = state['param_confirm'].get(key)
        if confirmed is not None and abs(confirmed - value) < tol:
            return True
        time.sleep(0.2)

    log_takeoff(f"WARNING: {key}={value} not confirmed — FC may not have applied it.")
    return False


def set_param_first_match(master, candidates, log_label):
    """Try each (name, value) in order; return True on first confirmed set."""
    for name, value in candidates:
        tol = 1.0 if name.startswith('WPNAV_') else 0.05
        if set_param(master, name, value, tol=tol):
            log_takeoff(f"{log_label}: {name}={value} confirmed.")
            return True
    log_takeoff(f"NOTE: none of {[c[0] for c in candidates]} confirmed for "
                f"{log_label} — using FC defaults.")
    return False


def configure_gentle_motion(master):
    """Caps GUIDED approach speed/accel — tries WP_* (4.6+) then legacy WPNAV_*."""
    log_takeoff("Configuring gentle motion limits (anti-overshoot)...")
    set_param_first_match(master, [
        ('WP_ACC', MAX_ACCEL_XY_MPS2),
        ('WPNAV_ACCEL', MAX_ACCEL_XY_MPS2 * 100.0),
    ], 'XY accel')
    set_param_first_match(master, [
        ('WP_ACC_Z', MAX_ACCEL_Z_MPS2),
        ('WPNAV_ACCEL_Z', MAX_ACCEL_Z_MPS2 * 100.0),
    ], 'Z accel')
    set_param_first_match(master, [
        ('WP_SPD', APPROACH_SPEED_MPS),
        ('WPNAV_SPEED', APPROACH_SPEED_MPS * 100.0),
    ], 'horizontal speed')
    set_param_first_match(master, [
        ('WP_SPD_UP', MAX_ASCENT_SPEED_MPS),
        ('WPNAV_SPEED_UP', MAX_ASCENT_SPEED_MPS * 100.0),
    ], 'ascent speed')
    set_param_first_match(master, [
        ('WP_SPD_DN', APPROACH_SPEED_MPS),
        ('WPNAV_SPEED_DN', APPROACH_SPEED_MPS * 100.0),
    ], 'descent speed (pre-LAND legs)')
    set_param(master, b'WP_YAW_BEHAVIOR', 0, tol=0.5)


def lock_yaw_behavior(master, timeout=5.0):
    """GUIDED's yaw/yaw_rate 'ignore' bits in SET_POSITION_TARGET_LOCAL_NED
    only mean 'don't use this message's yaw field' — with none supplied the
    FC falls back to WP_YAW_BEHAVIOR, which by default faces the next
    waypoint (why the cross pattern used to rotate on each leg even though
    position tracking was accurate). Setting WP_YAW_BEHAVIOR=0 disables that
    globally; send_position_target() also locks yaw per-command as a backup."""
    log_takeoff("Locking yaw behavior → WP_YAW_BEHAVIOR = 0 (never change yaw)...")
    _safe_send('param_set WP_YAW_BEHAVIOR', master.mav.param_set_send,
               master.target_system, master.target_component,
               b'WP_YAW_BEHAVIOR', 0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)

    start = time.time()
    while time.time() - start < timeout:
        with lock:
            confirmed = state['param_wp_yaw_behavior']
        if confirmed is not None and abs(confirmed - 0) < 0.5:
            log_takeoff("WP_YAW_BEHAVIOR confirmed: yaw locked during GUIDED moves.")
            return True
        time.sleep(0.3)

    log_takeoff("WARNING: WP_YAW_BEHAVIOR not confirmed — relying on per-command "
                "yaw lock in send_position_target() instead.")
    return False


def execute_takeoff(master, target_alt):
    log_takeoff(f"Sending takeoff command — target {target_alt:.2f} m...")
    _safe_send('takeoff', master.mav.command_long_send,
               master.target_system, master.target_component,
               mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
               0, 0, 0, 0, 0, 0, 0, target_alt)
    with lock:
        state['flight_active'] = True
        state['target_x'] = state['lpos_x']
        state['target_y'] = state['lpos_y']
        state['target_alt'] = target_alt
        # Fresh geofence anchor for this flight — send_position_target() bounds
        # every subsequent GUIDED move relative to this point.
        state['origin_x'] = state['lpos_x']
        state['origin_y'] = state['lpos_y']
    log_takeoff("Takeoff commanded — watch BAROMETER/RANGEFINDER panels for climb.")


def send_position_target(master, x, y, alt, yaw=None):
    """Commands a local-NED position setpoint (GUIDED mode); velocity/accel/
    force always ignored, letting AC_PosControl handle the move.
      yaw=None      → heading follows WP_YAW_BEHAVIOR (faces travel direction)
      yaw=<radians> → heading locked to that value for this command

    Clamps (x, y) before sending, since this vehicle has no absolute XY
    source and a diverged EKF or a command race must never fly toward a
    corrupted target:
      1. distance from CURRENT position (MAX_POSITION_CMD_STEP_M)
      2. distance from the TAKEOFF origin (MAX_RADIUS_FROM_ORIGIN_M)
    """
    with lock:
        cx, cy = state['lpos_x'], state['lpos_y']
        ox, oy = state['origin_x'], state['origin_y']

    dx, dy = x - cx, y - cy
    step = math.hypot(dx, dy)
    if step > MAX_POSITION_CMD_STEP_M:
        scale = MAX_POSITION_CMD_STEP_M / step
        x, y = cx + dx * scale, cy + dy * scale
        log_takeoff(f"WARNING: position command clamped — requested "
                    f"{step:.2f}m step, capped to {MAX_POSITION_CMD_STEP_M:.2f}m")

    if ox is not None:
        radius = math.hypot(x - ox, y - oy)
        if radius > MAX_RADIUS_FROM_ORIGIN_M:
            scale = MAX_RADIUS_FROM_ORIGIN_M / radius
            x, y = ox + (x - ox) * scale, oy + (y - oy) * scale
            log_takeoff(f"WARNING: position command outside "
                        f"{MAX_RADIUS_FROM_ORIGIN_M:.1f}m geofence — clamped "
                        f"back toward takeoff origin")

    if yaw is None:
        type_mask = 0b0000111111111000  # ignore vel, accel, force, yaw, yaw_rate
        yaw_field = 0.0
    else:
        type_mask = 0b0000101111111000  # ignore vel, accel, force, yaw_rate — yaw is set
        yaw_field = yaw
    _safe_send('position_target', master.mav.set_position_target_local_ned_send,
               0, master.target_system, master.target_component,
               mavutil.mavlink.MAV_FRAME_LOCAL_NED, type_mask,
               x, y, -alt, 0, 0, 0, 0, 0, 0, yaw_field, 0)
    with lock:
        state['target_x'] = x
        state['target_y'] = y
        state['target_alt'] = alt


def hold_current_position(master, yaw=None):
    """Re-commands the vehicle's own current position, cancelling whatever
    GUIDED setpoint it was last flying toward. Callers that break off a move
    (e.g. fly_search_pattern() spotting the marker mid-leg) must call this
    before handing off, or the vehicle keeps coasting toward the abandoned
    target (bench-confirmed 2026-08-22)."""
    with lock:
        cx, cy, alt = state['lpos_x'], state['lpos_y'], state['lpos_z']
    send_position_target(master, cx, cy, alt, yaw=yaw)


def wait_until_position_reached(target_x, target_y, tol=POS_REACHED_TOL_M,
                                 timeout=POS_REACHED_TIMEOUT):
    start = time.time()
    while time.time() - start < timeout:
        if should_abort_for_safety():
            return False
        with lock:
            cx, cy = state['lpos_x'], state['lpos_y']
        if math.hypot(cx - target_x, cy - target_y) <= tol:
            return True
        time.sleep(0.2)
    return False


def marker_visible_confirmed(frames=MARKER_DETECT_CONFIRM_FRAMES, interval=0.1):
    """Requires `frames` consecutive visible reads, not just one, before
    counting as a real detection — a single-frame glimpse mid-leg used to
    trigger handoff even though it usually vanished again a moment later."""
    for i in range(frames):
        with lock:
            visible = state['marker_visible']
        if not visible:
            return False
        if i < frames - 1:
            time.sleep(interval)
    return True


def wait_until_position_reached_or_marker(target_x, target_y, tol=POS_REACHED_TOL_M,
                                           timeout=POS_REACHED_TIMEOUT):
    """Like wait_until_position_reached(), but also returns once the ArUco
    landing marker is confirmed visible, so search can hand off mid-leg."""
    start = time.time()
    while time.time() - start < timeout:
        if should_abort_for_safety():
            return 'abort'
        with lock:
            marker_seen = state['marker_visible']
            cx, cy = state['lpos_x'], state['lpos_y']
        if marker_seen and marker_visible_confirmed():
            return 'marker'
        if math.hypot(cx - target_x, cy - target_y) <= tol:
            return 'reached'
        time.sleep(0.2)
    return 'timeout'


def fly_search_pattern(master, arm_length=CROSS_ARM_LENGTH_M, alt=TARGET_ALT):
    """Flies center → arm tip → center legs: first an X (four diagonal
    corners), then a cross (four cardinal directions), checking for the
    ArUco landing marker before/during every leg and breaking off the
    instant it's seen. Returns True if found, False if the pattern
    completed (or was aborted) without seeing it — caller lands in place
    in that case.

    Between the two phases, if the marker still hasn't been found, runs
    one origin-marker re-center pass (nudge_over_origin_marker(), same
    nudges as the post-takeoff correction) to correct any drift built up
    during the X phase before the cross-phase legs are anchored.

    Leg targets are body-relative (via body_offset_to_ned()), not raw
    +x/+y on world-frame local position — this vehicle has no compass/GPS
    yaw source, so lpos_x/y's "north" is just whatever direction the nose
    pointed at EKF-origin time, and differs every flight (bench-confirmed
    2026-08-18)."""
    with lock:
        cx, cy = state['lpos_x'], state['lpos_y']  # current hover = pattern center
        lock_yaw = math.radians(state['yaw'])       # heading held for the whole pattern
    log_takeoff(f"Search pattern starting — center ({cx:.2f}, {cy:.2f}), "
                f"arm {arm_length:.2f} m, yaw locked at {math.degrees(lock_yaw):.1f}° "
                f"— watching for ArUco {LANDING_MARKER_ID}")

    def leg_target(fwd, right):
        north, east = body_offset_to_ned(fwd, right, lock_yaw)
        return cx + north, cy + east

    # Diagonal reach: fwd/right components scaled so the corner still sits
    # arm_length away from center (not arm_length on each axis).
    diag = arm_length / math.sqrt(2)

    # Phase 1: X — the four diagonal corners.
    phase1_legs = [
        ('Forward-Right', *leg_target(diag, diag)),
        ('Center', cx, cy),
        ('Backward-Left', *leg_target(-diag, -diag)),
        ('Center', cx, cy),
        ('Forward-Left', *leg_target(diag, -diag)),
        ('Center', cx, cy),
        ('Backward-Right', *leg_target(-diag, diag)),
        ('Center', cx, cy),
    ]

    def run_legs(legs):
        """Runs one phase's legs. Returns 'found', 'abort', or 'done'."""
        for name, tx, ty in legs:
            if should_abort_for_safety():
                log_takeoff(f"Search pattern aborted before {name} leg")
                return 'abort'
            with lock:
                marker_seen = state['marker_visible']
            if marker_seen and marker_visible_confirmed():
                log_takeoff(f"ArUco {LANDING_MARKER_ID} marker spotted before {name} leg "
                            f"— breaking off search.")
                hold_current_position(master, yaw=lock_yaw)
                return 'found'

            log_takeoff(f"Search pattern → {name} leg  ({tx:.2f}, {ty:.2f})")
            send_position_target(master, tx, ty, alt, yaw=lock_yaw)
            result = wait_until_position_reached_or_marker(tx, ty)
            if result == 'marker':
                log_takeoff(f"ArUco {LANDING_MARKER_ID} marker detected during {name} leg "
                            f"— breaking off search.")
                hold_current_position(master, yaw=lock_yaw)
                return 'found'
            if result == 'abort':
                log_takeoff(f"Search pattern aborted during {name} leg")
                return 'abort'
            if result == 'timeout':
                log_takeoff(f"WARNING: {name} leg not reached within "
                            f"{POS_REACHED_TIMEOUT:.0f}s / {POS_REACHED_TOL_M:.2f}m tolerance.")
        return 'done'

    result = run_legs(phase1_legs)
    if result == 'found':
        return True
    if result == 'abort':
        return False

    # X phase done, marker not found — re-center on the origin marker
    # (same nudges as the post-takeoff correction) before anchoring the
    # cross-phase legs, then re-capture cx/cy so those legs are built off
    # the corrected position rather than the pre-nudge one.
    nudge_over_origin_marker(master)
    if should_abort_for_safety():
        log_takeoff("Search pattern aborted after phase 1 re-center")
        return False
    with lock:
        cx, cy = state['lpos_x'], state['lpos_y']

    # Phase 2: cross — the four cardinal directions, only reached if
    # the X phase above didn't already find the marker.
    phase2_legs = [
        ('Forward', *leg_target(arm_length, 0)),
        ('Center', cx, cy),
        ('Backward', *leg_target(-arm_length, 0)),
        ('Center', cx, cy),
        ('Right', *leg_target(0, arm_length)),
        ('Center', cx, cy),
        ('Left', *leg_target(0, -arm_length)),
        ('Center', cx, cy),
    ]

    result = run_legs(phase2_legs)
    if result == 'found':
        return True

    log_takeoff("Search pattern complete — marker not found.")
    return False


def search_and_land_sequence(master):
    """[s]: runs fly_search_pattern() and hands off straight into
    align_and_land_sequence() the instant the marker is seen — no separate
    [p] press needed. If the pattern completes without a detection, it just
    holds at pattern end."""
    with lock:
        state['pattern_active'] = True
    found = False
    abort_now = False
    try:
        set_param_first_match(master, [
            ('WP_SPD', SEARCH_SPEED_MPS),
            ('WPNAV_SPEED', SEARCH_SPEED_MPS * 100.0),
        ], 'search horizontal speed')
        lock_yaw_behavior(master)
        found = fly_search_pattern(master)
    except Exception as e:
        log_takeoff(f"ERROR: search pattern crashed: {e}")
    finally:
        with lock:
            abort_now = state['abort_requested'] or state['mode'] in MANUAL_MODES
            # Flip to preland_active in the same locked section that clears
            # pattern_active, so try_start_sequence() never sees a gap with
            # no sequence flagged active.
            if found and not abort_now:
                state['preland_active'] = True
            state['pattern_active'] = False

    if found and not abort_now:
        log_takeoff(f"ArUco {LANDING_MARKER_ID} marker found during search — "
                    f"auto-starting align + land.")
        align_and_land_sequence(master)
    elif found:
        with lock:
            state['preland_active'] = False
        log_takeoff("Marker found but abort/manual mode active — not auto-landing.")


def force_land_mode(master, timeout=8.0):
    return force_mode(master, "LAND", timeout,
                       success_msg="LAND mode active — vehicle descending.")


def land_sequence(master):
    with lock:
        state['land_active'] = True
    try:
        force_land_mode(master)
    except Exception as e:
        log_takeoff(f"ERROR: land sequence crashed: {e}")
    finally:
        with lock:
            state['land_active'] = False


def body_offset_to_ned(fwd, right, yaw_rad):
    north = fwd * math.cos(yaw_rad) - right * math.sin(yaw_rad)
    east = fwd * math.sin(yaw_rad) + right * math.cos(yaw_rad)
    return north, east


def proportional_step(offset_m):
    step = APPROACH_GAIN * offset_m
    cap = APPROACH_MAX_STEP_FAR_M if abs(offset_m) > APPROACH_FAR_OFFSET_M else APPROACH_MAX_STEP_M
    if abs(step) > cap:
        step = math.copysign(cap, step)
    return step


def wait_for_slow_horizontal(max_speed=APPROACH_VEL_LIMIT_MPS, timeout=3.0):
    start = time.time()
    while time.time() - start < timeout:
        if should_abort_for_safety():
            return False
        with lock:
            speed = math.hypot(state['lvel_x'], state['lvel_y'])
        if speed <= max_speed:
            return True
        time.sleep(0.1)
    return False


def nudge_over_origin_marker(master, max_nudges=ORIGIN_NUDGE_MAX_ATTEMPTS,
                              tol=ORIGIN_NUDGE_TOL_M):
    """Runs right after takeoff: if the ArUco origin marker is visible,
    nudges toward it with the same proportional-step math as
    align_over_marker(), capped at max_nudges — a coarse re-anchor, not a
    landing-precision pass, so it always terminates quickly. Skips if the
    marker isn't visible at takeoff."""
    with lock:
        visible = state['origin_marker_visible']
    if not visible:
        log_takeoff(f"Origin marker {ORIGIN_MARKER_ID} not visible at takeoff — "
                    f"skipping re-center.")
        return

    log_takeoff(f"Origin marker {ORIGIN_MARKER_ID} visible — re-centering "
                f"(up to {max_nudges} nudge(s))...")
    with lock:
        align_alt = state['lpos_z']
        yaw = math.radians(state['yaw'])

    for attempt in range(1, max_nudges + 1):
        if should_abort_for_safety():
            log_takeoff("Origin re-center aborted")
            return
        with lock:
            visible = state['origin_marker_visible']
            fwd = state['origin_marker_fwd_m']
            right = state['origin_marker_right_m']
            cx, cy = state['lpos_x'], state['lpos_y']
        if not visible:
            log_takeoff(f"Origin marker lost during re-center (attempt {attempt}) "
                        f"— continuing mission from here.")
            return

        offset = math.hypot(fwd, right)
        if offset <= tol:
            log_takeoff(f"Origin re-center: within {tol:.2f} m after "
                        f"{attempt - 1} nudge(s) — done.")
            return

        north_off, east_off = body_offset_to_ned(fwd, right, yaw)
        step_n = proportional_step(north_off)
        step_e = proportional_step(east_off)
        tx, ty = cx + step_n, cy + step_e
        log_takeoff(f"Origin re-center nudge {attempt}/{max_nudges}: offset "
                    f"{offset:.2f} m (fwd {fwd:+.2f}, right {right:+.2f}) → "
                    f"step ({step_n:+.3f}, {step_e:+.3f})")
        send_position_target(master, tx, ty, align_alt, yaw=yaw)
        wait_for_slow_horizontal()
        time.sleep(ALIGN_SETTLE_SEC)

    log_takeoff(f"Origin re-center: used all {max_nudges} nudge(s) — "
                f"continuing mission from here.")


def align_over_marker(master, tol=ALIGN_TOL_STAGE1_M, timeout=ALIGN_TIMEOUT_SEC):
    """Proportional nudge alignment. Small fractional steps, velocity
    gating, and stable-frame confirmation reduce overshoot on optical-flow
    dead reckoning. Vision correction ends here; landing is plain FC LAND
    afterward.

    One continuous loop rather than "wait for detection" then "track": if
    the marker isn't currently visible, fly toward last_marker_x/y (the
    world-frame position camera_aruco_thread() stamps on every sighting)
    and escalate to a small local search after MARKER_LOST_RESEARCH_SEC if
    it still hasn't reappeared. Only waits outright if the marker has never
    been seen at all this flight (last_marker_ts == 0)."""
    log_takeoff("Alignment: starting...")
    start = time.time()
    stable = 0
    lock_yaw = None
    ever_seen = False

    # Altitude held fixed for the whole pass — re-sampling it each loop
    # would let a nudge's tilt-induced slant-range blip compound into climb.
    with lock:
        align_alt = state['lpos_z']

    lost_since = None
    researched = False
    last_lost_log = 0.0

    while time.time() - start < timeout:
        if should_abort_for_safety():
            log_takeoff("Alignment aborted")
            return False

        with lock:
            visible = state['marker_visible']
            fwd = state['marker_fwd_m']
            right = state['marker_right_m']
            yaw = math.radians(state['yaw'])
            cx, cy = state['lpos_x'], state['lpos_y']
            horiz_speed = math.hypot(state['lvel_x'], state['lvel_y'])
            last_x, last_y = state['last_marker_x'], state['last_marker_y']
            last_ts = state['last_marker_ts']

        if lock_yaw is None:
            lock_yaw = yaw

        if not visible:
            stable = 0
            now = time.time()

            if last_ts == 0.0:
                # Never seen this marker yet this flight — nothing to fly
                # toward, just wait for a first sighting.
                if now - last_lost_log >= 1.0:
                    log_takeoff("Alignment: waiting for marker detection...")
                    last_lost_log = now
                time.sleep(0.1)
                continue

            if lost_since is None:
                lost_since = now
                last_lost_log = now
                researched = False
                log_takeoff(f"Marker not visible — flying to last known position "
                            f"({last_x:.2f}, {last_y:.2f})")
                send_position_target(master, last_x, last_y, align_alt, yaw=lock_yaw)

            elapsed_lost = now - lost_since

            if elapsed_lost >= MARKER_LOST_RESEARCH_SEC and not researched:
                researched = True
                log_takeoff(f"Still not visible after {MARKER_LOST_RESEARCH_SEC:.0f}s — "
                            f"running a local search pattern to reacquire.")
                with lock:
                    state['pattern_active'] = True
                try:
                    reacquired = fly_search_pattern(master, arm_length=LOST_SEARCH_ARM_M, alt=align_alt)
                finally:
                    with lock:
                        state['pattern_active'] = False
                if reacquired:
                    log_takeoff("Local search reacquired the marker — resuming alignment.")
                    lost_since = None
                else:
                    log_takeoff("WARNING: local search did not reacquire the marker "
                                "— giving up this alignment pass.")
                    return False
            elif now - last_lost_log >= 1.0:
                log_takeoff(f"Still not visible ({elapsed_lost:.1f}s) — holding near last "
                            f"known position.")
                last_lost_log = now

            time.sleep(0.25)
            continue

        ever_seen = True
        lost_since = None
        researched = False

        offset = math.hypot(fwd, right)

        if offset <= tol:
            stable += 1
            log_takeoff(f"Centered ({offset:.2f} m) — stable {stable}/{ALIGN_STABLE_FRAMES}")
            if stable >= ALIGN_STABLE_FRAMES:
                log_takeoff("Alignment complete — committing to landing.")
                return True
            time.sleep(0.2)
            continue

        # Decayed, not zeroed: a single noisy/overshoot reading just outside
        # tol shouldn't erase an otherwise-good streak.
        stable = max(0, stable - 2)
        if horiz_speed > APPROACH_VEL_LIMIT_MPS:
            time.sleep(0.1)
            continue

        north_off, east_off = body_offset_to_ned(fwd, right, yaw)
        step_n = proportional_step(north_off)
        step_e = proportional_step(east_off)
        if abs(fwd) < APPROACH_MIN_STEP_M:
            step_n = 0.0
        if abs(right) < APPROACH_MIN_STEP_M:
            step_e = 0.0
        if step_n == 0.0 and step_e == 0.0:
            time.sleep(0.2)
            continue

        tx, ty = cx + step_n, cy + step_e
        step_dist = math.hypot(step_n, step_e)
        log_takeoff(f"Nudge {offset:.2f} m (fwd {fwd:+.2f}, right {right:+.2f}) "
                    f"→ step {step_dist:.3f} m")
        send_position_target(master, tx, ty, align_alt, yaw=lock_yaw)
        wait_for_slow_horizontal()
        time.sleep(ALIGN_SETTLE_SEC)

    if not ever_seen:
        log_takeoff("WARNING: marker not detected within timeout.")
    else:
        log_takeoff("WARNING: alignment timeout — landing from current position anyway.")
    return False


def spawn_post_landing_report():
    """LAND-mode hook (called from land_and_wait_for_touchdown as soon as
    LAND mode is confirmed active, not at touchdown -- POST_LAND_SEARCH_ONLY
    means only search-phase frames are ever read, and those are already
    fully captured by the time align+land even starts, so there's no need
    to wait for the descent + touchdown-confirmation dead time too): runs
    ar_probe_batch_process.py on this flight's capture folder in the
    background and prints the resulting probe report into the console's own
    LOG panel. Bench/dev tooling only, mirroring the target real-time
    architecture's approach -- the competition-scored grid/sector path
    stays the MATLAB/Simulink pipeline (CLAUDE.md, RPI-ARCHITECTURE-OVERVIEW.MD).
    Never blocks the caller: does its own waiting inside a daemon thread, so
    the flight-critical land-wait loop above returns immediately regardless
    of how long this takes."""
    if not POST_LAND_AUTO_PROCESS:
        return
    with lock:
        run_dir = state['capture_run_dir']
    if not run_dir or not os.path.exists(os.path.join(run_dir, 'manifest.csv')):
        return  # training capture disabled, or nothing captured this flight

    def worker():
        script = os.path.join(SCRIPT_DIR, 'ar_probe_batch_process.py')
        # '-u': unbuffered stdout, or the subprocess's own progress/detection
        # prints sit in its pipe buffer and only arrive in one lump at exit --
        # defeats the whole point of streaming them below.
        cmd = [sys.executable, '-u', script, run_dir,
               '--weights', POST_LAND_WEIGHTS, '--imgsz', str(POST_LAND_IMGSZ)]
        if POST_LAND_SEARCH_ONLY:
            cmd.append('--search-only')
        if not POST_LAND_ANNOTATE:
            cmd.append('--no-annotate')
        log_takeoff(f"Processing captures for probe report ({os.path.basename(run_dir)})...")
        t0 = time.time()
        try:
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, bufsize=1)
        except OSError as e:
            log_takeoff(f"WARNING: probe report subprocess failed to start: {e}")
            return

        # Stream the subprocess's own progress/detection lines into the LOG
        # panel live (it already prints "Grid LOCKED...", "Probe in X ->
        # sector Y", periodic elapsed-time lines, and the final probe report
        # itself) -- otherwise the console sits blank for the whole run.
        # threading.Timer enforces the timeout independently of the read
        # loop below, since a hung subprocess that never writes a line would
        # otherwise block forever on the blocking readline underneath it.
        timed_out = threading.Event()

        def _kill_on_timeout():
            timed_out.set()
            if proc.poll() is None:
                proc.kill()

        timer = threading.Timer(600, _kill_on_timeout)
        timer.start()
        tail = deque(maxlen=5)
        try:
            for line in proc.stdout:
                line = line.rstrip()
                if line:
                    log_takeoff(line)
                    tail.append(line)
        finally:
            timer.cancel()
            proc.stdout.close()

        returncode = proc.wait()
        elapsed = time.time() - t0
        if timed_out.is_set():
            log_takeoff(f"WARNING: probe report subprocess timed out after {elapsed:.0f}s.")
            return
        if returncode != 0:
            tail_msg = tail[-1] if tail else 'no output'
            log_takeoff(f"WARNING: probe report failed after {elapsed:.0f}s: {tail_msg}")
            return
        log_takeoff(f"Probe report complete ({elapsed:.0f}s).")

    threading.Thread(target=worker, daemon=True).start()


def land_and_wait_for_touchdown(master):
    """Plain FC-side LAND (alignment already happened in GUIDED). Only calls
    it a real touchdown if the vehicle disarmed while in LAND, level, and
    slow — so an in-air kill-switch/crash disarm isn't mistaken for one."""
    if not force_land_mode(master):
        return False

    # Fire the probe report the moment LAND mode is confirmed, not at
    # touchdown: POST_LAND_SEARCH_ONLY means it only ever reads search-phase
    # frames, and the search phase finished before align+land even started
    # -- every frame it will use is already on disk. LAND mode is also
    # FC-autonomous descent (no more Pi-driven alignment nudges), so this no
    # longer competes with a safety-critical loop the way starting it during
    # align/land would. Measured 2026-09-01: saves the ~6-13s gap between
    # LAND-mode-active and touchdown that was previously dead time.
    spawn_post_landing_report()

    wait_start = time.time()
    was_in_land = False
    while True:
        if mission_aborted() or in_manual_mode():
            log_takeoff("Align + land aborted during descent")
            return False

        with lock:
            armed = state['armed']
            mode = state['mode']
            roll, pitch = state['roll'], state['pitch']
            speed = math.hypot(state['lvel_x'], state['lvel_y'])

        if mode == 'LAND':
            was_in_land = True

        if not armed:
            level = abs(roll) < 30.0 and abs(pitch) < 30.0
            slow = speed < 1.0
            if was_in_land and level and slow:
                log_takeoff("Touchdown detected (disarmed, level, slow) — "
                            "landing complete.")
            else:
                log_takeoff(f"WARNING: disarmed unexpectedly (LAND active="
                            f"{was_in_land}, roll={roll:.0f}deg, "
                            f"pitch={pitch:.0f}deg, speed={speed:.1f}m/s) — "
                            f"this does NOT look like a normal touchdown. "
                            f"Inspect the vehicle before re-arming.")
            return True

        if time.time() - wait_start > LAND_WATCHDOG_SEC:
            log_takeoff(f"WARNING: still armed after {LAND_WATCHDOG_SEC:.0f}s "
                        f"in LAND — check vehicle manually.")
            return False

        time.sleep(0.2)


def descend_to_prealign_altitude(master, target_alt=PRELAND_ALT_M,
                                  tol=POS_REACHED_TOL_M, timeout=POS_REACHED_TIMEOUT):
    """Descends to target_alt while nudging toward the marker on X/Y, so
    drift picked up during descent doesn't wait for the second alignment
    pass to get corrected. Position is re-read from live state every loop,
    and pacing after each nudge scales to the step's expected flight time."""
    with lock:
        cx, cy = state['lpos_x'], state['lpos_y']
        yaw = math.radians(state['yaw'])
    log_takeoff(f"Descending to {target_alt:.2f} m for second alignment pass...")
    send_position_target(master, cx, cy, target_alt, yaw=yaw)

    start = time.time()
    alt = None
    while time.time() - start < timeout:
        if should_abort_for_safety():
            log_takeoff("Descent to pre-land altitude aborted")
            return False

        with lock:
            alt = state['lpos_z']
            visible = state['marker_visible']
            fwd = state['marker_fwd_m']
            right = state['marker_right_m']
            cx, cy = state['lpos_x'], state['lpos_y']

        if abs(alt - target_alt) <= tol:
            log_takeoff(f"Reached {target_alt:.2f} m (current {alt:.2f} m).")
            return True

        if visible and (abs(fwd) >= APPROACH_MIN_STEP_M or abs(right) >= APPROACH_MIN_STEP_M):
            north_off, east_off = body_offset_to_ned(fwd, right, yaw)
            step_n = proportional_step(north_off) if abs(fwd) >= APPROACH_MIN_STEP_M else 0.0
            step_e = proportional_step(east_off) if abs(right) >= APPROACH_MIN_STEP_M else 0.0
            if step_n != 0.0 or step_e != 0.0:
                tx, ty = cx + step_n, cy + step_e
                step_dist = math.hypot(step_n, step_e)
                log_takeoff(f"Descent nudge {math.hypot(fwd, right):.2f} m "
                            f"(fwd {fwd:+.2f}, right {right:+.2f}) → step {step_dist:.3f} m")
                send_position_target(master, tx, ty, target_alt, yaw=yaw)
                time.sleep(max(0.2, step_dist / APPROACH_SPEED_MPS))
                continue

        time.sleep(0.2)

    log_takeoff(f"WARNING: did not reach {target_alt:.2f} m within {timeout:.0f}s "
                f"(last altitude {alt:.2f} m) — continuing anyway.")
    return False


def align_and_land_sequence(master):
    """Align, descend to PRELAND_ALT_M, realign tighter, then plain LAND
    (vision only nudges before LAND is requested — no PLND_* fusion)."""
    with lock:
        state['preland_active'] = True
    try:
        log_takeoff(f"Align + land sequence starting (target: ArUco {LANDING_MARKER_ID})...")
        configure_gentle_motion(master)

        if should_abort_for_safety():
            log_takeoff("Align + land aborted before alignment")
            return

        stage1_aligned = align_over_marker(master, tol=ALIGN_TOL_STAGE1_M)
        if should_abort_for_safety():
            return

        if not stage1_aligned:
            log_takeoff("First-pass alignment failed — skipping descend/second pass, "
                        "landing from current position.")
            land_and_wait_for_touchdown(master)
            return

        descend_to_prealign_altitude(master)
        if should_abort_for_safety():
            return

        aligned = align_over_marker(master, tol=ALIGN_TOL_STAGE2_M)
        if should_abort_for_safety():
            return

        with lock:
            still_visible = state['marker_visible']
            fwd, right = state['marker_fwd_m'], state['marker_right_m']
        if aligned and still_visible:
            off = math.hypot(fwd, right)
            log_takeoff(f"Alignment verification before LAND: marker at "
                        f"(fwd {fwd:+.2f}, right {right:+.2f}), offset {off:.2f} m — "
                        f"{'within' if off <= ALIGN_TOL_STAGE2_M else 'OUTSIDE'} "
                        f"{ALIGN_TOL_STAGE2_M:.2f} m tolerance.")
        elif not aligned:
            log_takeoff("Second-pass alignment incomplete — landing from current position anyway.")

        land_and_wait_for_touchdown(master)
    except Exception as e:
        log_takeoff(f"ERROR: align + land sequence crashed: {e}")
    finally:
        with lock:
            state['preland_active'] = False


def takeoff_sequence(master, target_alt=TARGET_ALT):
    with lock:
        state['takeoff_active'] = True
    try:
        set_local_ekf_origin(master)
        time.sleep(1)

        configure_gentle_motion(master)

        if should_abort_for_safety():
            log_takeoff("Takeoff aborted before GUIDED/arm")
            return

        if not force_guided_mode(master):
            return

        execute_takeoff(master, target_alt)
    except Exception as e:
        log_takeoff(f"ERROR: takeoff sequence crashed: {e}")
    finally:
        with lock:
            state['takeoff_active'] = False


def wait_until_altitude_reached(target_alt, tol=POS_REACHED_TOL_M, timeout=POS_REACHED_TIMEOUT):
    """Like wait_until_position_reached(), but for Z. Only [M] needs this —
    [t]/[p]/[s] leave arrival to the pilot."""
    start = time.time()
    while time.time() - start < timeout:
        if should_abort_for_safety():
            return False
        with lock:
            alt = state['lpos_z']
        if abs(alt - target_alt) <= tol:
            return True
        time.sleep(0.2)
    return False


def auto_mission_sequence(master, target_alt=TARGET_ALT):
    """[M]: hands-off mission — arm, GUIDED, settle, takeoff, then: marker
    already visible → precision landing; else one search pattern pass,
    handing off to precision landing the moment the marker appears. If that
    pass finds nothing, lands in place (no retry)."""
    with lock:
        state['auto_active'] = True
    try:
        set_local_ekf_origin(master)
        time.sleep(1)
        configure_gentle_motion(master)

        if should_abort_for_safety():
            log_takeoff("Auto mission aborted before arm/GUIDED")
            return
        if not force_arm(master):
            return
        if not force_guided_mode(master):
            return

        log_takeoff(f"Armed & GUIDED — waiting {AUTO_ARM_GUIDED_SETTLE_SEC:.0f}s "
                    f"before takeoff...")
        time.sleep(AUTO_ARM_GUIDED_SETTLE_SEC)

        if should_abort_for_safety():
            log_takeoff("Auto mission aborted before takeoff")
            return

        execute_takeoff(master, target_alt)

        if should_abort_for_safety():
            return

        if wait_until_altitude_reached(target_alt):
            log_takeoff(f"Altitude reached — waiting {AUTO_MARKER_CHECK_DELAY_SEC:.0f}s "
                        f"before checking for the marker...")
        else:
            log_takeoff(f"WARNING: did not reach {target_alt:.2f} m within "
                        f"{POS_REACHED_TIMEOUT:.0f}s — continuing anyway, waiting "
                        f"{AUTO_MARKER_CHECK_DELAY_SEC:.0f}s before checking for the marker...")
        if should_abort_for_safety():
            return

        nudge_over_origin_marker(master)
        if should_abort_for_safety():
            return

        # Explicit, uniquely-parseable anchor for the MATLAB/build_manifests.py
        # pipeline: this is the pose (position AND yaw) everything downstream
        # should be made relative to — the drone's position right after
        # correcting its own takeoff drift against the origin marker at
        # TARGET_ALT, not the raw EKF-origin/takeoff point set back in
        # set_local_ekf_origin()/execute_takeoff(). See
        # docs/MOSAIC-PIPELINE-WALKTHROUGH.MD Stage 3/4.
        with lock:
            lock_x, lock_y, lock_yaw = state['lpos_x'], state['lpos_y'], state['yaw']
        log_takeoff(f"Mission origin locked at ({lock_x:.2f}, {lock_y:.2f}) m, "
                    f"yaw {lock_yaw:.1f}° — treating as pattern origin/takeoff "
                    f"spot for this flight.")

        time.sleep(AUTO_MARKER_CHECK_DELAY_SEC)

        if should_abort_for_safety():
            return
        with lock:
            visible = state['marker_visible']

        if visible:
            log_takeoff("Auto mission: marker visible — going straight to "
                        "precision landing.")
            align_and_land_sequence(master)
            return

        log_takeoff("Auto mission: marker not visible — starting search pattern "
                    "(single pass).")
        with lock:
            state['pattern_active'] = True
        try:
            found = fly_search_pattern(master)
        finally:
            with lock:
                state['pattern_active'] = False

        if should_abort_for_safety():
            return
        if found:
            log_takeoff("Auto mission: marker found during search — "
                        "switching to precision landing.")
            align_and_land_sequence(master)
            return

        log_takeoff("Auto mission: marker not found after one search pass — "
                    "landing in place.")
        with lock:
            state['land_active'] = True
        try:
            land_and_wait_for_touchdown(master)
        finally:
            with lock:
                state['land_active'] = False
    except Exception as e:
        log_takeoff(f"ERROR: auto mission crashed: {e}")
    finally:
        with lock:
            state['auto_active'] = False


def try_start_sequence(key, active_key, target_fn, verb, noun, require_guided=False):
    """Shared gate for the [t]/[l]/[s]/[p]/[M] handlers: starts target_fn()
    as a daemon thread if the FC is connected, no sequence is already
    running, and (for search/preland) the vehicle is armed & in GUIDED.
    Checks all sequence flags so only one ever runs at a time."""
    with lock:
        any_active = (state['takeoff_active'] or state['land_active']
                      or state['pattern_active'] or state['preland_active']
                      or state['auto_active'] or state['abort_active']
                      or state['drift_land_active'])
        is_connected = state['connected']
        is_armed = state['armed']
        mode = state['mode']
    m = master_holder['master']
    if not is_connected or not m:
        log_takeoff(f"Cannot {verb} — FC not connected yet")
    elif any_active:
        log_takeoff(f"Cannot {verb} — another sequence is already running "
                    f"— ignoring [{key}]")
    elif in_manual_mode(mode):
        log_takeoff(f"Cannot {verb} — FC in manual mode ({mode})")
    elif require_guided and not (is_armed and mode == "GUIDED"):
        log_takeoff(f"Cannot {verb} — vehicle must be armed & in GUIDED "
                    f"(hover it first via [t])")
    else:
        clear_abort()
        threading.Thread(target=target_fn, args=(m,), daemon=True).start()


# ── Build error/warning list ──────────────────────────────────────────────────
def build_issues(s, now):
    issues = []

    if not s['connected']:
        issues.append(('CRIT', 'FC not connected  (/dev/ttyACM0)'))
        return issues

    if s['abort_requested']:
        issues.append(('WARN', 'ABORT requested — sequence stopping / holding'))

    if s['drift_land_active']:
        issues.append(('CRIT', 'RANGEFINDER/EKF DRIFT — auto-landing'))
    elif s['z_drift_since']:
        gap = abs(s['rng_dist'] - s['lpos_z'])
        issues.append(('WARN', f'Rangefinder/EKF altitude mismatch {gap:.2f} m — '
                                f'{now - s["z_drift_since"]:.1f}s of {Z_DRIFT_ABORT_SEC:.0f}s'))

    present = s['sens_present']
    health = s['sens_health']
    enabled = s['sens_enabled']
    for bit, name in SENSOR_BITS:
        if present & bit:
            if not (health & bit):
                issues.append(('ERR', f'{name}: UNHEALTHY'))
            elif not (enabled & bit):
                issues.append(('WARN', f'{name}: disabled'))

    ts_map = [
        ('ts_imu', 'IMU  (ICM42688P)'),
        ('ts_att', 'AHRS / Attitude'),
        ('ts_baro', 'Barometer'),
        ('ts_gps', 'GPS'),
        ('ts_ekf', 'EKF'),
        ('ts_flow', 'Optical Flow'),
        ('ts_rng', 'Rangefinder'),
        ('ts_batt', 'Battery sensor'),
        ('ts_rc', 'RC Receiver'),
    ]
    for key, name in ts_map:
        ts = s[key]
        if ts == 0:
            issues.append(('WARN', f'{name}: no data received yet'))
        elif now - ts > TIMEOUT_SEC:
            issues.append(('ERR', f'{name}: timeout  ({now-ts:.1f}s ago)'))

    if s['ts_gps']:
        fx = s['gps_fix']
        if fx < 3:
            issues.append(('WARN', f'GPS fix: {GPS_FIX.get(fx,"?")}  (need 3D)'))
        if s['gps_sats'] < 6:
            issues.append(('WARN', f'GPS sats: {s["gps_sats"]}  (need ≥ 6)'))
        if s['gps_hdop'] > 2.0:
            issues.append(('WARN', f'GPS HDOP: {s["gps_hdop"]:.2f}  (high, >2.0)'))

    if s['ts_ekf']:
        flags = s['ekf_flags']
        ekf_bits = [
            (0x0001, 'EKF attitude estimate bad'),
            (0x0002, 'EKF horiz velocity bad'),
            (0x0004, 'EKF vert velocity bad'),
            (0x0008, 'EKF horiz position bad'),
            (0x0010, 'EKF vert position bad'),
        ]
        for bit, label in ekf_bits:
            if not (flags & bit):
                issues.append(('WARN', label))
        if s['ekf_vel_var'] > 1.0:
            issues.append(('WARN', f'EKF vel variance high: {s["ekf_vel_var"]:.3f}'))
        if s['ekf_ph_var'] > 1.0:
            issues.append(('WARN', f'EKF pos horiz var high: {s["ekf_ph_var"]:.3f}'))

    if s['ts_batt']:
        if 0 < s['batt_v'] < 14.0:
            issues.append(('WARN', f'Battery low: {s["batt_v"]:.2f} V'))
        if 0 <= s['batt_pct'] < 20:
            issues.append(('CRIT', f'Battery critical: {s["batt_pct"]}%'))

    VIB_THRESH = 30.0
    for axis, val in [('X', s['vib_x']), ('Y', s['vib_y']), ('Z', s['vib_z'])]:
        if val > VIB_THRESH:
            issues.append(('WARN', f'Vibration {axis} high: {val:.1f} m/s²'))
    if s['clip0'] or s['clip1'] or s['clip2']:
        issues.append(('WARN',
            f'IMU clipping: {s["clip0"]}/{s["clip1"]}/{s["clip2"]}'))

    if s['ts_flow']:
        if s['flow_qual'] < 50:
            issues.append(('WARN', f'Optical flow quality: {s["flow_qual"]}/255'))
        else:
            issues.append(('OK', f'Optical flow quality: {s["flow_qual"]}/255'))
    else:
        issues.append(('WARN', 'Optical flow quality: no data yet'))

    if s['takeoff_active']:
        issues.append(('WARN', f'TAKEOFF SEQUENCE RUNNING: {s["takeoff_status"]}'))
        if s['lvel_z'] > ASCENT_RATE_WARN_MPS + 0.15:
            issues.append(('WARN',
                f'Ascent rate {s["lvel_z"]:.2f} m/s looks high (>{ASCENT_RATE_WARN_MPS:.2f} m/s)'))
    if s['land_active']:
        issues.append(('WARN', f'LAND SEQUENCE RUNNING: {s["takeoff_status"]}'))
    if s['pattern_active']:
        issues.append(('WARN', f'SEARCH PATTERN RUNNING: {s["takeoff_status"]}'))
        live_speed = math.hypot(s['lvel_x'], s['lvel_y'])
        if live_speed > HORIZ_RATE_WARN_MPS + 0.15:
            issues.append(('WARN',
                f'Horiz. speed {live_speed:.2f} m/s looks high (>{HORIZ_RATE_WARN_MPS:.2f} m/s)'))

    if s['preland_active']:
        issues.append(('WARN', f'ALIGN + LAND RUNNING: {s["takeoff_status"]}'))
        if not s['cam_connected']:
            issues.append(('ERR', 'Alignment camera not connected'))
        elif not s['marker_visible']:
            issues.append(('WARN', f'ArUco {LANDING_MARKER_ID} landing marker not currently visible'))
    elif not s['cam_connected']:
        issues.append(('WARN', 'Alignment camera (Logitech Brio): not connected'))

    if (s['auto_active'] and not s['takeoff_active'] and not s['pattern_active']
            and not s['preland_active'] and not s['land_active']):
        issues.append(('WARN', 'AUTO MISSION RUNNING: waiting to check for marker'))

    if not issues:
        issues.append(('OK', 'All sensors nominal'))

    return issues


# ── Curses UI ─────────────────────────────────────────────────────────────────
def run_ui(stdscr):
    curses.start_color()
    curses.use_default_colors()
    curses.init_pair(1, curses.COLOR_GREEN, -1)
    curses.init_pair(2, curses.COLOR_YELLOW, -1)
    curses.init_pair(3, curses.COLOR_RED, -1)
    curses.init_pair(4, curses.COLOR_CYAN, -1)
    curses.init_pair(5, curses.COLOR_WHITE, -1)
    curses.init_pair(6, curses.COLOR_MAGENTA, -1)
    curses.curs_set(0)
    stdscr.nodelay(True)

    C_OK = curses.color_pair(1) | curses.A_BOLD
    C_WARN = curses.color_pair(2) | curses.A_BOLD
    C_ERR = curses.color_pair(3) | curses.A_BOLD
    C_CRIT = curses.color_pair(3) | curses.A_BOLD | curses.A_BLINK
    C_HEAD = curses.color_pair(4) | curses.A_BOLD
    C_NORM = curses.color_pair(5)
    C_SEC = curses.color_pair(6) | curses.A_BOLD

    def safe_addstr(row, col, text, attr=C_NORM):
        h, w = stdscr.getmaxyx()
        if row < 0 or row >= h - 1 or col < 0:
            return
        avail = w - col - 1
        if avail <= 0:
            return
        try:
            stdscr.addstr(row, col, text[:avail], attr)
        except curses.error:
            pass

    while True:
        ch = stdscr.getch()
        if ch == ord('q'):
            break
        elif ch == ord('t'):
            try_start_sequence('t', 'takeoff_active', takeoff_sequence, 'takeoff', 'Takeoff')
        elif ch == ord('l'):
            try_start_sequence('l', 'land_active', land_sequence, 'land', 'Land')
        elif ch == ord('s'):
            try_start_sequence('s', 'pattern_active', search_and_land_sequence,
                                'search + land', 'Search + land', require_guided=True)
        elif ch == ord('p'):
            try_start_sequence('p', 'preland_active', align_and_land_sequence,
                                'align + land', 'Align + land', require_guided=True)
        elif ch in (ord('m'), ord('M')):
            try_start_sequence('M', 'auto_active', auto_mission_sequence,
                                'auto mission', 'Auto mission')
        elif ch == ord('a'):
            m = master_holder['master']
            if m is not None:
                with lock:
                    already_aborting = state['abort_active']
                    if not already_aborting:
                        state['abort_active'] = True
                if already_aborting:
                    log_takeoff("Abort already in progress — ignoring [a]")
                else:
                    threading.Thread(target=abort_hold, args=(m,), daemon=True).start()

        h, w = stdscr.getmaxyx()
        mid = w // 2
        now = time.time()
        stdscr.erase()

        with lock:
            s = dict(state)
            s['rc'] = list(state['rc'])
            s['takeoff_log'] = list(state['takeoff_log'])

        m = master_holder['master']
        if m is not None:
            check_rangefinder_ekf_drift(s, m)

        issues = build_issues(s, now)
        log_telemetry_row(s, now)

        title = '  SpeedyBee F405 V4  |  Sensor + Takeoff Console  |  ArduPilot MAVLink  '
        safe_addstr(0, max(0, (w - len(title)) // 2), title, C_HEAD)

        conn_txt = ' CONNECTED ' if s['connected'] else ' NO LINK  '
        conn_col = C_OK if s['connected'] else C_ERR
        armed_txt = ' ARMED ' if s['armed'] else ' DISARMED '
        armed_col = C_ERR if s['armed'] else C_OK
        mode_txt = f' Mode: {s["mode"]} '
        if s['takeoff_active']:
            tk_txt = ' TAKEOFF ACTIVE '
        elif s['preland_active']:
            tk_txt = ' ALIGN + LAND '
        elif s['land_active']:
            tk_txt = ' LANDING '
        elif s['pattern_active']:
            tk_txt = ' SEARCHING '
        else:
            tk_txt = ''

        safe_addstr(1, 1, conn_txt, conn_col)
        safe_addstr(1, 1 + len(conn_txt) + 1, armed_txt, armed_col)
        safe_addstr(1, 1 + len(conn_txt) + len(armed_txt) + 2, mode_txt, C_HEAD)
        if tk_txt:
            safe_addstr(1, 1 + len(conn_txt) + len(armed_txt) + len(mode_txt) + 3,
                        tk_txt, C_CRIT)

        safe_addstr(2, 0, '─' * (w - 1), C_HEAD)

        safe_addstr(3, 1, ' ◀  SENSOR HEALTH & ERRORS', C_HEAD)
        safe_addstr(3, mid + 2, '    LIVE SENSOR DATA  ▶', C_HEAD)

        for r in range(2, h - 1):
            try:
                stdscr.addch(r, mid, curses.ACS_VLINE)
            except curses.error:
                pass
        try:
            stdscr.addch(2, mid, curses.ACS_TTEE)
        except curses.error:
            pass

        # ── LEFT panel ──
        lr = 4
        for level, msg in issues:
            if lr >= h - 1:
                break
            icon, col = {
                'OK': ('  ✓  ', C_OK),
                'WARN': ('  ⚠  ', C_WARN),
                'ERR': ('  ✗  ', C_ERR),
                'CRIT': ('  ‼  ', C_CRIT),
            }.get(level, ('     ', C_NORM))
            safe_addstr(lr, 1, f'{icon}{msg}', col)
            lr += 1

        if s['takeoff_log'] and lr < h - 1:
            lr += 1
            safe_addstr(lr, 1, '── LOG ──', C_HEAD)
            lr += 1
            wrap_width = max(10, mid - 4)  # stay left of the panel divider at `mid`
            avail_rows = max(0, (h - 1) - lr)
            # Walk the log NEWEST-first, wrapping each line, and stop once
            # the wrapped output would no longer fit -- so whatever fits on
            # screen is always the most recent lines, sized to however much
            # room this terminal actually has (previously hard-capped to
            # the last 5 raw lines regardless of screen size, which is why
            # a fast burst of many probe-detection lines during the
            # post-land report would blow straight past it and only the
            # final few would ever be visible).
            visible = []
            used = 0
            for line in reversed(s['takeoff_log']):
                wrapped = textwrap.wrap(line, wrap_width) or ['']
                if used + len(wrapped) > avail_rows:
                    break
                visible.append((line, wrapped))
                used += len(wrapped)
            for line, wrapped in reversed(visible):
                if line.startswith('ERROR'):
                    log_col = C_ERR
                elif line.startswith('WARNING'):
                    log_col = C_WARN
                else:
                    log_col = C_NORM
                for wline in wrapped:
                    safe_addstr(lr, 1, f'  {wline}', log_col)
                    lr += 1

        # ── RIGHT panel ──
        rr = [4]

        def sec(title):
            safe_addstr(rr[0], mid + 2, f'── {title} ──', C_SEC)
            rr[0] += 1

        def kv(label, value, warn=False):
            line = f'  {label:<24}{value}'
            col = C_WARN if warn else C_OK
            safe_addstr(rr[0], mid + 2, line, col)
            rr[0] += 1

        sec('IMU  (ICM42688P  built-in)')
        kv('Accel  X / Y / Z  (g)',
           f'{s["ax"]:+.3f}   {s["ay"]:+.3f}   {s["az"]:+.3f}')
        kv('Gyro   X / Y / Z  (rad/s)',
           f'{s["gx"]:+.4f}  {s["gy"]:+.4f}  {s["gz"]:+.4f}')
        kv('Mag    X / Y / Z  (mGauss)',
           f'{s["mx"]:+.1f}  {s["my"]:+.1f}  {s["mz"]:+.1f}')

        sec('AHRS / ATTITUDE  (built-in)')
        kv('Roll            (deg)', f'{s["roll"]:+8.2f}')
        kv('Pitch           (deg)', f'{s["pitch"]:+8.2f}')
        kv('Yaw             (deg)', f'{s["yaw"]:+8.2f}')
        kv('Roll / Pitch / Yaw rate',
           f'{s["roll_rate"]:+.2f}  {s["pitch_rate"]:+.2f}  {s["yaw_rate"]:+.2f}')

        sec('BAROMETER  (built-in)')
        kv('Pressure        (hPa)', f'{s["baro_press"]:.2f}')
        kv('Temperature     (°C)', f'{s["baro_temp"]:.1f}')
        kv('Altitude        (m)', f'{s["baro_alt"]:.2f}')

        sec('GPS  M8N  (external)')
        fix_str = GPS_FIX.get(s['gps_fix'], 'Unknown')
        kv('Fix type', fix_str, warn=(s['gps_fix'] < 3 and s['ts_gps'] > 0))
        kv('Satellites', str(s['gps_sats']), warn=(s['gps_sats'] < 6 and s['ts_gps'] > 0))
        kv('HDOP', f'{s["gps_hdop"]:.2f}', warn=(s['gps_hdop'] > 2.0 and s['ts_gps'] > 0))
        kv('Latitude   (deg)', f'{s["gps_lat"]:.6f}')
        kv('Longitude  (deg)', f'{s["gps_lon"]:.6f}')
        kv('GPS Alt    (m)', f'{s["gps_alt"]:.2f}')
        kv('Speed      (m/s)', f'{s["gps_spd"]:.2f}')

        sec('EKF  STATUS  (built-in fusion)')
        kv('Flags (hex)', f'0x{s["ekf_flags"]:04X}')
        kv('Vel variance', f'{s["ekf_vel_var"]:.4f}', warn=(s['ekf_vel_var'] > 1.0))
        kv('Pos horiz variance', f'{s["ekf_ph_var"]:.4f}', warn=(s['ekf_ph_var'] > 1.0))
        kv('Pos vert  variance', f'{s["ekf_pv_var"]:.4f}', warn=(s['ekf_pv_var'] > 1.0))

        sec('OPTICAL FLOW  (external)')
        kv('Flow X / Y   (rad/s)', f'{s["flow_x"]:+.4f}  {s["flow_y"]:+.4f}')
        kv('Comp vel X/Y (m/s)', f'{s["flow_vx"]:+.3f}  {s["flow_vy"]:+.3f}')
        kv('Quality      (0-255)', str(s['flow_qual']),
           warn=(s['ts_flow'] > 0 and s['flow_qual'] < 50))
        kv('Ground dist  (m)', f'{s["flow_gnd"]:.3f}')

        sec('RANGEFINDER  (external)')
        kv('Distance     (m)', f'{s["rng_dist"]:.3f}')
        kv('Signal quality', str(s['rng_qual']))

        sec('BATTERY  +  CURRENT SENSOR  (built-in)')
        kv('Voltage      (V)', f'{s["batt_v"]:.2f}', warn=(0 < s['batt_v'] < 14.0))
        kv('Current      (A)', f'{s["batt_a"]:.2f}')
        kv('Remaining    (%)', str(s['batt_pct']), warn=(0 <= s['batt_pct'] < 20))

        sec('VIBRATION  (built-in IMU derived)')
        kv('Vib X/Y/Z   (m/s²)',
           f'{s["vib_x"]:.2f}  {s["vib_y"]:.2f}  {s["vib_z"]:.2f}',
           warn=any(v > 30 for v in [s['vib_x'], s['vib_y'], s['vib_z']]))
        kv('IMU clip counts',
           f'{s["clip0"]} / {s["clip1"]} / {s["clip2"]}',
           warn=bool(s['clip0'] or s['clip1'] or s['clip2']))

        sec('RC RECEIVER  (external  SBUS)')
        rc = s['rc']
        kv('CH 1-4  (µs)', f'{rc[0]}  {rc[1]}  {rc[2]}  {rc[3]}')
        kv('CH 5-8  (µs)', f'{rc[4]}  {rc[5]}  {rc[6]}  {rc[7]}')
        kv('CH 9-12 (µs)', f'{rc[8]}  {rc[9]}  {rc[10]}  {rc[11]}')

        sec('LOCAL POSITION  (EKF output)')
        kv('Pos N / E / Up (m)',
           f'{s["lpos_x"]:+.2f}  {s["lpos_y"]:+.2f}  {s["lpos_z"]:+.2f}')
        kv('Vel N / E / Up (m/s)',
           f'{s["lvel_x"]:+.2f}  {s["lvel_y"]:+.2f}  {s["lvel_z"]:+.2f}')

        sec(f'MARKER ALIGNMENT  (Logitech Brio  →  ArUco {LANDING_MARKER_ID})')
        kv('Camera', 'connected' if s['cam_connected'] else 'not connected',
           warn=not s['cam_connected'])
        marker_fresh = s['ts_marker'] > 0 and (now - s['ts_marker']) <= MARKER_LOST_TIMEOUT
        kv('Marker visible', 'YES' if s['marker_visible'] else 'no',
           warn=not (s['marker_visible'] and marker_fresh))
        kv('Offset fwd / right (m)', f'{s["marker_fwd_m"]:+.2f}  {s["marker_right_m"]:+.2f}')
        marker_off = math.hypot(s['marker_fwd_m'], s['marker_right_m'])
        within_tol = marker_off <= ALIGN_TOL_STAGE2_M
        kv(f'Within {ALIGN_TOL_STAGE2_M:.2f} m tolerance (final pass)',
           'YES' if (s['marker_visible'] and marker_fresh and within_tol) else 'no',
           warn=not (s['marker_visible'] and marker_fresh and within_tol))
        kv('Align gain / max step',
           f'{APPROACH_GAIN:.0%} / {APPROACH_MAX_STEP_M:.2f} m')
        kv('Approx. distance  (m)', f'{s["marker_dist_m"]:.2f}')
        cam_offset_unset = (CAMERA_OFFSET_FWD_M == 0.0 and CAMERA_OFFSET_RIGHT_M == 0.0)
        kv('Cam mount offset (m)',
           f'fwd {CAMERA_OFFSET_FWD_M:+.2f}  right {CAMERA_OFFSET_RIGHT_M:+.2f}'
           + ('  — UNMEASURED' if cam_offset_unset else ''),
           warn=cam_offset_unset)

        sec('FLIGHT CONTROL  [t] takeoff  [s] search+land  [p] preland  [l] land  [M] auto')
        if s['param_wp_acc'] is not None:
            xy_txt = f'{s["param_wp_acc"]:.2f} m/s² (FC confirmed)'
            xy_warn = abs(s['param_wp_acc'] - MAX_ACCEL_XY_MPS2) > 0.05
        elif s['param_wpnav_accel'] is not None:
            xy_txt = f'{s["param_wpnav_accel"]/100.0:.2f} m/s² (FC confirmed)'
            xy_warn = abs(s['param_wpnav_accel']/100.0 - MAX_ACCEL_XY_MPS2) > 0.05
        else:
            xy_txt = f'{MAX_ACCEL_XY_MPS2:.2f} m/s² (target, not confirmed)'
            xy_warn = True
        kv('Accel cap  XY', xy_txt, warn=xy_warn)

        if s['param_wp_acc_z'] is not None:
            z_txt = f'{s["param_wp_acc_z"]:.2f} m/s² (FC confirmed)'
            z_warn = abs(s['param_wp_acc_z'] - MAX_ACCEL_Z_MPS2) > 0.05
        elif s['param_wpnav_accel_z'] is not None:
            z_txt = f'{s["param_wpnav_accel_z"]/100.0:.2f} m/s² (FC confirmed)'
            z_warn = abs(s['param_wpnav_accel_z']/100.0 - MAX_ACCEL_Z_MPS2) > 0.05
        else:
            z_txt = f'{MAX_ACCEL_Z_MPS2:.2f} m/s² (target, not confirmed)'
            z_warn = True
        kv('Accel cap  Z', z_txt, warn=z_warn)

        if s['param_wp_spd'] is not None:
            spd_txt = f'{s["param_wp_spd"]:.2f} m/s (FC confirmed)'
            spd_warn = abs(s['param_wp_spd'] - APPROACH_SPEED_MPS) > 0.05
        elif s['param_wpnav_speed'] is not None:
            spd_txt = f'{s["param_wpnav_speed"]/100.0:.2f} m/s (FC confirmed)'
            spd_warn = abs(s['param_wpnav_speed']/100.0 - APPROACH_SPEED_MPS) > 0.05
        else:
            spd_txt = f'{APPROACH_SPEED_MPS:.2f} m/s (target, not confirmed)'
            spd_warn = True
        kv('Approach speed', spd_txt, warn=spd_warn)

        yaw_confirmed = s['param_wp_yaw_behavior']
        yaw_txt = 'locked (FC confirmed)' if yaw_confirmed == 0 \
            else 'not yet confirmed — per-command lock still active'
        kv('Yaw behavior', yaw_txt, warn=(yaw_confirmed != 0))

        live_ascent_exceeds = s['lvel_z'] > ASCENT_RATE_WARN_MPS + 0.15
        kv('Live ascent rate', f'{s["lvel_z"]:+.2f} m/s', warn=live_ascent_exceeds)
        live_speed = math.hypot(s['lvel_x'], s['lvel_y'])
        live_hz_exceeds = live_speed > HORIZ_RATE_WARN_MPS + 0.15
        kv('Live horiz. speed', f'{live_speed:.2f} m/s', warn=live_hz_exceeds)

        footer = ('  [t] takeoff  |  [s] search + auto-land  |  [p] align + land  |  '
                   '[M] auto mission  |  [l] land  |  [a] abort/hold  |  [q] quit  |  '
                   '10 Hz refresh  ')
        safe_addstr(h - 1, 0, footer, C_HEAD)

        stdscr.refresh()
        time.sleep(0.1)


# ── Entry point ───────────────────────────────────────────────────────────────
def main():
    global CAM_FRAME_W, CAM_FRAME_H, USE_NEW_CAM_CALIBRATION
    choice = input("Camera source — Enter for gc2093 (144° fisheye, calibrated, 1920x1080), "
                   "or type 'brio' for the Logitech Brio 100 (1280x720, uncalibrated): ").strip().lower()
    if choice == 'brio':
        CAM_FRAME_W, CAM_FRAME_H = BRIO_CAM_FRAME_W, BRIO_CAM_FRAME_H
        USE_NEW_CAM_CALIBRATION = False
        print('Camera source: Logitech Brio 100 (uncalibrated fallback intrinsics)')
    else:
        print('Camera source: gc2093 (144° fisheye, calibrated, 1920x1080)')
    stamp = start_logging()
    print(f'Logging this session to {LOG_DIR}/{stamp}_{SCRIPT_NAME}_events.log and _telemetry.csv')
    print(f'Scanning for SpeedyBee F405 V4 on ttyACM*/ttyUSB* at {BAUD} baud...')
    t = threading.Thread(target=mavlink_thread, daemon=True)
    t.start()
    cam_t = threading.Thread(target=camera_aruco_thread, daemon=True)
    cam_t.start()
    time.sleep(1.5)          # give MAVLink + camera threads time to connect
    try:
        curses.wrapper(run_ui)
    finally:
        stop_logging()
    print('Console closed.')


if __name__ == '__main__':
    main()
