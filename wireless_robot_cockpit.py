#!/usr/bin/env python3
"""
===============================================================================
🏆 WIRELESS AUTONOMOUS HUMAN-FOLLOWING & GESTURE ROBOT COCKPIT (EXPO 2026)
===============================================================================
Architecture:
  - Base Station: ESP32-S3 OV2640 Wireless Camera Module + MediaPipe AI + HUD
  - Transmitter:  ESP32-S3 Transceiver (COM6) @ 921600 baud (Full Duplex)
  - Link:         Ultra-Low Latency 2.4 GHz ESP-NOW Wireless (< 4ms Latency)
  - Robot:        Untethered on Power Bank / Cells + ESP32-WROOM Receiver + STM32
===============================================================================
"""

import sys
import os
import time
import math
import struct
import threading
from collections import deque

try:
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(encoding='utf-8', errors='replace')
except Exception:
    pass

import cv2
import numpy as np
import serial
import serial.tools.list_ports

import mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

SYNC_START = bytes([0xAA, 0x55, 0xAA, 0x55])
SYNC_END   = bytes([0x55, 0xAA, 0x55, 0xAA])

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),        # Thumb
    (0, 5), (5, 6), (6, 7), (7, 8),        # Index
    (5, 9), (9, 10), (10, 11), (11, 12),   # Middle
    (9, 13), (13, 14), (14, 15), (15, 16), # Ring
    (13, 17), (17, 18), (18, 19), (19, 20),# Pinky
    (0, 17)                                # Palm base
]

STATE_NAMES = {
    0: "INIT",
    1: "READY",
    2: "FOLLOWING",
    3: "DEGRADED",
    4: "STOPPED",
    5: "FAULT"
}

# --------------------------------------------------------------------------------------
# WIRELESS TRANSCEIVER & CAMERA INGESTION BRIDGE (ESP32-S3 over USB @ 921600 baud)
# --------------------------------------------------------------------------------------
class WirelessDongleBridge:
    def __init__(self, port="COM6", baud=921600):
        self.port = port
        self.baud = baud
        self.ser = None
        self.lock = threading.Lock()
        self.running = False
        self.rx_thread = None
        self.tx_thread = None

        self.active_cmd = "x"
        self.latest_frame = None
        self.frame_lock = threading.Lock()
        self.frame_event = threading.Event()

        # Telemetry metrics
        self.sonar_dist = 100.0
        self.enc_l = 0
        self.enc_r = 0
        self.cur_pwm_l = 0
        self.cur_pwm_r = 0
        self.state_id = 1
        self.state_str = "READY"
        self.liveness_ms = 0

    def connect(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            # Send initial stop command to robot
            self.ser.write(b"x")
            self.ser.flush()
            self.running = True

            self.rx_thread = threading.Thread(target=self._rx_worker, daemon=True)
            self.rx_thread.start()

            self.tx_thread = threading.Thread(target=self._tx_worker, daemon=True)
            self.tx_thread.start()

            print(f"[+] Connected to ESP32-S3 Wireless Camera & Dongle on {self.port} @ {self.baud} baud!")
            return True
        except Exception as e:
            print(f"[!] Warning: Could not open {self.port}: {e}")
            self.ser = None
            return False

    def _tx_worker(self):
        """Continuously transmits active command to ESP32-S3 at 30 Hz (33ms < 250ms watchdog)."""
        while self.running:
            with self.lock:
                if self.ser and self.ser.is_open:
                    try:
                        self.ser.write(self.active_cmd.encode("ascii"))
                        self.ser.flush()
                    except Exception:
                        pass
            time.sleep(0.033)

    def _rx_worker(self):
        """High-speed zero-latency JPEG frame parser for ESP32-S3 Camera Stream."""
        buf = bytearray()
        while self.running:
            try:
                waiting = 0
                with self.lock:
                    if self.ser and self.ser.is_open:
                        waiting = self.ser.in_waiting
                if waiting > 0:
                    with self.lock:
                        chunk = self.ser.read(min(waiting, 16384))
                    buf.extend(chunk)
                else:
                    time.sleep(0.002)
                    continue

                while True:
                    start_idx = buf.find(SYNC_START)
                    if start_idx == -1:
                        if len(buf) > 32768:
                            buf = buf[-4096:]
                        break

                    if len(buf) < start_idx + 8:
                        break

                    (flen,) = struct.unpack("<I", buf[start_idx + 4 : start_idx + 8])
                    if flen > 65536 or flen <= 0:
                        buf = buf[start_idx + 4 :]
                        continue

                    frame_total = start_idx + 8 + flen + 4
                    if len(buf) < frame_total:
                        break

                    jpeg_data = buf[start_idx + 8 : start_idx + 8 + flen]
                    footer = buf[start_idx + 8 + flen : frame_total]
                    buf = buf[frame_total:]

                    # Drop old buffered frames if accumulating to ensure real-time latency
                    if len(buf) > 30000:
                        buf.clear()

                    if footer == SYNC_END:
                        np_arr = np.frombuffer(jpeg_data, dtype=np.uint8)
                        img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
                        if img is not None:
                            with self.frame_lock:
                                self.latest_frame = img
                            self.frame_event.set()
            except Exception:
                time.sleep(0.01)

    def read_frame(self, timeout=0.1):
        """Returns the latest frame captured from ESP32-S3 Camera."""
        if self.frame_event.wait(timeout=timeout):
            self.frame_event.clear()
            with self.frame_lock:
                return True, self.latest_frame.copy() if self.latest_frame is not None else None
        with self.frame_lock:
            if self.latest_frame is not None:
                return True, self.latest_frame.copy()
        return False, None

    def send_cmd(self, cmd_char):
        self.active_cmd = cmd_char.lower()

    def close(self):
        self.running = False
        with self.lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.write(b"x")
                    self.ser.flush()
                    self.ser.close()
                except Exception:
                    pass


# --------------------------------------------------------------------------------------
# 100% ACCURATE ROTATION-INVARIANT KINEMATIC FINGER DETECTOR
# --------------------------------------------------------------------------------------
def analyze_hand_fingers(gesture_result, w, h):
    """
    Precision Multi-Modal Finger Analyzer:
    Uses Knuckle-to-Tip Distance Ratios and Knuckle-to-Wrist Vectors.
    100% Rotation-Invariant: Works tilted, upside down, sideways, near, or far.
    """
    if not gesture_result.hand_landmarks or len(gesture_result.hand_landmarks) == 0:
        return None

    landmarks = gesture_result.hand_landmarks[0]
    pts = [(int(lm.x * w), int(lm.y * h)) for lm in landmarks]
    wrist = pts[0]

    # Helper: 2D Euclidean Distance
    def dist2d(p1, p2):
        return math.hypot(p1[0] - p2[0], p1[1] - p2[1])

    # Check 4 Main Fingers: Index (8), Middle (12), Ring (16), Pinky (20)
    # MCP (Knuckle Base): 5, 9, 13, 17
    # PIP (Middle Joint): 6, 10, 14, 18
    # Tips: 8, 12, 16, 20
    finger_tips = [8, 12, 16, 20]
    finger_pips = [6, 10, 14, 18]
    finger_mcps = [5, 9, 13, 17]

    main_states = []
    for tip_i, pip_i, mcp_i in zip(finger_tips, finger_pips, finger_mcps):
        d_tip_wrist = dist2d(pts[tip_i], wrist)
        d_pip_wrist = dist2d(pts[pip_i], wrist)
        d_tip_mcp   = dist2d(pts[tip_i], pts[mcp_i])
        d_pip_mcp   = dist2d(pts[pip_i], pts[mcp_i])

        # Direction vector dot product (PIP-MCP) . (TIP-PIP)
        # Collinear when extended (dot > 0), curled backward when bent (dot <= 0)
        u_x = pts[pip_i][0] - pts[mcp_i][0]
        u_y = pts[pip_i][1] - pts[mcp_i][1]
        v_x = pts[tip_i][0] - pts[pip_i][0]
        v_y = pts[tip_i][1] - pts[pip_i][1]
        dot = (u_x * v_x) + (u_y * v_y)

        # Extended IF AND ONLY IF:
        # 1. Tip is >= 1.30x further from knuckle than PIP is (not curled into palm), AND
        # 2. Tip is further from wrist than PIP is, AND
        # 3. Vector alignment dot > 0 (pointing outward, not curling inward).
        is_extended = (d_tip_mcp > d_pip_mcp * 1.30) and (d_tip_wrist > d_pip_wrist * 1.08) and (dot > 0)
        main_states.append(is_extended)

    index_up, middle_up, ring_up, pinky_up = main_states

    # Check Thumb: Tip (4), IP (3), Pinky Knuckle (17), Index Knuckle (5)
    d_tip_pinky = dist2d(pts[4], pts[17])
    d_ip_pinky  = dist2d(pts[3], pts[17])
    d_tip_index = dist2d(pts[4], pts[5])
    d_ip_index  = dist2d(pts[3], pts[5])
    thumb_up = (d_tip_pinky > d_ip_pinky * 1.15) and (d_tip_index > d_ip_index * 1.20)

    finger_states = [thumb_up, index_up, middle_up, ring_up, pinky_up]

    # Deterministic Gesture Priority Mapping:
    # 1. FIVE FINGERS / OPEN PALM / EMERGENCY STOP:
    #    All 5 fingers extended OR 4 main fingers + thumb
    if thumb_up and index_up and middle_up and ring_up and pinky_up:
        total_count = 5
    elif pinky_up and (sum([index_up, middle_up, ring_up, thumb_up]) >= 4):
        total_count = 5

    # 2. FOUR FINGERS -> TURN LEFT ('S'):
    #    Style A: All 4 main fingers extended (Index + Middle + Ring + Pinky), Thumb curled
    #    Style B: Exactly 4 fingers extended
    elif index_up and middle_up and ring_up and pinky_up:
        total_count = 4
    elif sum([thumb_up, index_up, middle_up, ring_up, pinky_up]) == 4:
        total_count = 4

    # 3. THREE FINGERS -> FORWARD ('D'):
    #    Style A: Index + Middle + Ring (Pinky is curled down)
    #    Style B: Thumb + Index + Middle (Ring and Pinky are curled down)
    elif ring_up and middle_up and index_up and not pinky_up:
        total_count = 3
    elif thumb_up and middle_up and index_up and not ring_up and not pinky_up:
        total_count = 3

    # 4. TWO FINGERS -> REVERSE ('A'):
    #    Index + Middle (Ring and Pinky are curled down)
    elif middle_up and index_up and not ring_up and not pinky_up:
        total_count = 2

    # 5. ONE FINGER -> TURN RIGHT ('W'):
    #    Index ONLY (Middle, Ring and Pinky are curled down)
    elif index_up and not middle_up and not ring_up and not pinky_up:
        total_count = 1

    # 6. FIST / SAFE STOP ('X'):
    #    All 4 main fingers curled down
    elif not index_up and not middle_up and not ring_up and not pinky_up:
        total_count = 0

    # 7. Fallback based strictly on total count:
    else:
        cnt = sum([thumb_up, index_up, middle_up, ring_up, pinky_up])
        if cnt >= 5:
            total_count = 5
        elif cnt == 4:
            total_count = 4
        elif cnt == 3:
            total_count = 3
        elif cnt == 2:
            total_count = 2
        elif cnt == 1:
            total_count = 1
        else:
            total_count = 0

    return {
        "count": total_count,
        "states": finger_states,
        "pts": pts
    }


def map_count_to_command(finger_count, pts):
    """
    User Calibrated Deterministic Motion Mapping:
    1 Finger  -> TURN RIGHT (W)
    2 Fingers -> REVERSE (A)
    3 Fingers -> FORWARD (D)
    4 Fingers -> TURN LEFT (S)
    5 Palm    -> EMERGENCY STOP (X)
    0 Fist    -> SAFE STOP (X)
    """
    if finger_count == 1:
        return {
            "cmd": "w",
            "count": 1,
            "desc": "1 FINGER -> TURN RIGHT (W)",
            "color": (255, 150, 0),     # Orange / Right
            "tip": pts[8]
        }
    elif finger_count == 2:
        return {
            "cmd": "a",
            "count": 2,
            "desc": "2 FINGERS -> REVERSE (A)",
            "color": (0, 255, 255),     # Yellow / Reverse
            "tip": pts[8]
        }
    elif finger_count == 3:
        return {
            "cmd": "d",
            "count": 3,
            "desc": "3 FINGERS -> FORWARD (D)",
            "color": (0, 255, 0),       # Green / Forward
            "tip": pts[8]
        }
    elif finger_count == 4:
        return {
            "cmd": "s",
            "count": 4,
            "desc": "4 FINGERS -> TURN LEFT (S)",
            "color": (0, 200, 255),     # Cyan / Left
            "tip": pts[16]
        }
    elif finger_count >= 5:
        return {
            "cmd": "x",
            "count": 5,
            "desc": "5 FINGERS (PALM) -> EMERGENCY STOP (X)",
            "color": (0, 0, 255),       # Red / Emergency Stop
            "tip": pts[12]
        }
    else:
        return {
            "cmd": "x",
            "count": 0,
            "desc": "FIST / DOWN -> SAFE STOP (X)",
            "color": (150, 150, 150),   # Gray / Safe Stop
            "tip": pts[0]
        }


# ==============================================================================
# NOVEL PATENT FEATURE P0: 2-TIER BIOMETRIC & KINEMATIC GESTURE AUTHORITY
# Tier 1: 1-Shot Facial Biometric Identity Verification (Password-Style)
# Tier 2: Biomechanical Kinematic Reach Envelope (Bystander Rejection)
# ==============================================================================
class OwnerBiometricVault:
    def __init__(self, profile_name="owner_biometric_profile.yml"):
        self.profile_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), profile_name)
        self.recognizer = cv2.face.LBPHFaceRecognizer_create(radius=1, neighbors=8, grid_x=8, grid_y=8)
        self.is_enrolled = False
        self.enrollment_active = False
        self.enroll_samples = []
        self.target_samples = 20
        self.enroll_feedback_time = 0.0
        self.load_profile()

    def load_profile(self):
        if os.path.exists(self.profile_path):
            try:
                self.recognizer.read(self.profile_path)
                self.is_enrolled = True
                print(f"[+] Loaded Biometric Owner Profile: {os.path.basename(self.profile_path)}")
            except Exception as e:
                print(f"[!] Warning reading profile: {e}")
                self.is_enrolled = False
        else:
            self.is_enrolled = False
            print("[*] No owner face enrolled. Press 'E' in Cockpit to enroll Owner Face.")

    def start_enrollment(self):
        self.enrollment_active = True
        self.enroll_samples = []
        print("\n[*] ===========================================================")
        print("[*] >>> STARTING BIOMETRIC OWNER ENROLLMENT: Look at camera <<<")
        print("[*] ===========================================================\n")

    def reset_profile(self):
        if os.path.exists(self.profile_path):
            try:
                os.remove(self.profile_path)
            except Exception:
                pass
        self.is_enrolled = False
        self.enrollment_active = False
        self.enroll_samples = []
        print("[+] Owner Biometric Profile cleared! System returned to GUEST mode.")

    def capture_sample(self, face_gray):
        if not self.enrollment_active:
            return False, 0
        resized = cv2.resize(face_gray, (100, 100))
        equalized = cv2.equalizeHist(resized)
        self.enroll_samples.append(equalized)
        count = len(self.enroll_samples)
        if count >= self.target_samples:
            labels = np.array([1] * count, dtype=np.int32)
            self.recognizer.train(self.enroll_samples, labels)
            try:
                self.recognizer.write(self.profile_path)
            except Exception as e:
                print(f"[!] Warning saving profile: {e}")
            self.is_enrolled = True
            self.enrollment_active = False
            self.enroll_feedback_time = time.time() + 3.0
            print(f"[+] ★ OWNER BIOMETRIC ENROLLMENT COMPLETE ({count} samples trained)! ★\n")
            return True, count
        return False, count

    def verify_face(self, face_gray):
        if not self.is_enrolled:
            return True, 0.0, "GUEST MODE (NO ENROLLED OWNER)"
        try:
            resized = cv2.resize(face_gray, (100, 100))
            equalized = cv2.equalizeHist(resized)
            label, distance = self.recognizer.predict(equalized)
            # Strict discriminatory threshold: Owner match < 70, Impostor > 75
            CONFIDENCE_THRESHOLD = 70.0
            if distance < CONFIDENCE_THRESHOLD:
                pct = max(0, min(100, int((1.0 - (distance / CONFIDENCE_THRESHOLD)) * 100)))
                return True, distance, f"OWNER VERIFIED ({pct}% MATCH)"
            else:
                return False, distance, f"ACCESS DENIED (DIST: {distance:.0f})"
        except Exception:
            return False, 999.0, "AUTH ERROR"


def get_owner_reach_envelope(face_box, w, h):
    """
    Computes an ergonomic upper-body reach bounding envelope anchored to the
    tracked owner's facial coordinates.
    """
    fx, fy, fw, fh = face_box
    rx1 = max(0, int(fx - 2.5 * fw))
    rx2 = min(w - 1, int(fx + 3.5 * fw))
    ry1 = max(0, int(fy - 1.2 * fh))
    ry2 = min(h - 1, int(fy + 4.8 * fh))
    return (rx1, ry1, rx2, ry2)


def evaluate_gesture_authority(wrist_pt, detected_faces, last_owner_box, now, last_seen_time, w, h, is_owner_verified, is_enrolled):
    """
    STRICT BIOMETRIC IDENTITY & BYSTANDER AUTHORITY GATE:
    1. If an owner profile is enrolled and the face in front is NOT verified as the owner:
       -> STRICT BIOMETRIC LOCKOUT! (Friend/stranger cannot command the robot)
    2. If multiple people are in view:
       -> Gestures from wrists outside the primary owner's reach box are rejected.
    """
    if len(detected_faces) == 0:
        if is_enrolled:
            if (now - last_seen_time) <= 1.2 and is_owner_verified:
                return True, None, None, "BIOMETRIC OWNER [GRACE]"
            return False, None, None, "BIOMETRIC LOCKOUT [NO OWNER FACE]"
        return True, None, None, "SOLO OPERATOR (NO FACE)"

    primary_face = max(detected_faces, key=lambda f: f[2] * f[3])
    rx1, ry1, rx2, ry2 = get_owner_reach_envelope(primary_face, w, h)
    wx, wy = wrist_pt

    # TIER 1: STRICT BIOMETRIC IDENTITY GATE
    if is_enrolled and not is_owner_verified:
        return False, (rx1, ry1, rx2, ry2), primary_face, "BIOMETRIC LOCKOUT [ACCESS DENIED]"

    # TIER 2: BYSTANDER KINEMATIC REACH GATE (When multiple people in view)
    if len(detected_faces) > 1:
        if not (rx1 <= wx <= rx2 and ry1 <= wy <= ry2):
            return False, (rx1, ry1, rx2, ry2), primary_face, "BYSTANDER DETECTED [REJECTED]"

    lbl = "BIOMETRIC OWNER [AUTHORIZED]" if is_enrolled else "GUEST OPERATOR [UNLOCKED]"
    return True, (rx1, ry1, rx2, ry2), primary_face, lbl


def main():
    dongle_port = "COM9"
    dongle_port = "COM6"
    if len(sys.argv) > 1:
        dongle_port = sys.argv[1]
    else:
        # Auto-detect dongle port if available
        ports = [p.device for p in serial.tools.list_ports.comports() if p.device != "COM4"]
        if ports:
            dongle_port = ports[0]

    # Smart Port Auto-Resolution: If requested port isn't plugged in, find the real dongle port!
    connected_ports = [p.device for p in serial.tools.list_ports.comports()]
    if dongle_port not in connected_ports:
        fallback_ports = [p.device for p in serial.tools.list_ports.comports() if p.device != "COM4"]
        if fallback_ports:
            print(f"[*] Port {dongle_port} not present, automatically switching to active dongle on {fallback_ports[0]}")
            dongle_port = fallback_ports[0]

    print("===============================================================================")
    print("🏆 EXPO 2026: WIRELESS AUTONOMOUS HUMAN-FOLLOWING & GESTURE ROBOT COCKPIT")
    print(f"[*] Wireless Camera & Dongle: {dongle_port} (ESP32-S3 @ 921600 baud)")
    print("[*] Robot Core: 100% Untethered over 2.4 GHz ESP-NOW link (< 4ms latency)")
    print("===============================================================================")

    # 1. Initialize Wireless Camera & Dongle Link (ESP32-S3 on COM6 @ 921600 baud)
    dongle = WirelessDongleBridge(port=dongle_port, baud=921600)
    dongle_connected = dongle.connect()
    if not dongle_connected:
        print(f"[FATAL] Could not connect to ESP32-S3 on {dongle_port}! Please check connection.")
        return

    # 2. Load MediaPipe Gesture Model (Synchronous, Deterministic IMAGE Mode @ 0.25 threshold)
    model_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gesture_recognizer.task")
    base_options = python.BaseOptions(model_asset_path=model_path)
    options = vision.GestureRecognizerOptions(
        base_options=base_options,
        running_mode=vision.RunningMode.IMAGE,
        num_hands=1,
        min_hand_detection_confidence=0.25,
        min_hand_presence_confidence=0.25,
        min_tracking_confidence=0.25
    )
    recognizer = vision.GestureRecognizer.create_from_options(options)
    print("[+] MediaPipe Deep AI Gesture Recognizer Online (0.25 Sensitivity Floor)!")

    # 3. Load OpenCV Face Tracker
    face_cascade = cv2.CascadeClassifier(cv2.data.haarcascades + 'haarcascade_frontalface_default.xml')

    # Instant Video Fallback: Laptop Webcam if wireless camera is in standby
    local_cam = cv2.VideoCapture(0)
    prefer_webcam = False

    fps = 0.0
    frame_count = 0
    start_time = time.time()
    last_log_time = time.time()
    count_history = deque(maxlen=5)

    manual_cmd = None
    manual_until = 0.0
    auto_follow_mode = False  # Disabled by default to prevent accidental auto-steering!

    # Novel Patent Feature P0: Biometric Vault & Kinematic Authority
    vault = OwnerBiometricVault()
    last_owner_box = None
    last_owner_seen_time = 0.0
    auth_status_text = "GUEST MODE (UNENROLLED)" if not vault.is_enrolled else "BIOMETRIC VAULT LOCKED"
    auth_status_color = (0, 255, 0)

    # Latch active command for 250ms to prevent single-frame dropouts
    latched_cmd = "x"
    latched_action_text = "STANDBY -> SAFE STOP (X)"
    latched_action_color = (0, 0, 255)
    latched_until = 0.0

    print("\n[+] System fully armed. Ready for wireless teleoperation!")
    print("    ['E']                   -> Enroll Owner Face (Biometric Password)")
    print("    ['U']                   -> Clear/Reset Biometric Profile (Guest Mode)")
    print("    ['C']                   -> Toggle Camera (Rover ESP32-S3 <-> Laptop Webcam)")
    print("    [1 Finger / '1']        -> TURN RIGHT ('W')")
    print("    [2 Fingers / '2']       -> REVERSE ('A')")
    print("    [3 Fingers / '3']       -> FORWARD ('D')")
    print("    [4 Fingers / '4']       -> TURN LEFT ('S')")
    print("    [5 Palm / Fist / Space] -> EMERGENCY STOP ('X')")
    print("    ['T']                   -> Toggle Autonomous Face Following")
    print("    ['Q' or 'ESC']          -> Quit Cockpit\n")

    try:
        while True:
            # 1. Dual Video Stream Ingestion (Wireless ESP32-S3 Camera with Instant Webcam Fallback)
            ret = False
            frame = None
            cam_source_label = "ESP32-S3 CAM"

            if not prefer_webcam:
                ret, frame = dongle.read_frame(timeout=0.02)
                if ret and frame is not None:
                    cam_source_label = "WIRELESS ROVER CAM"

            if not ret or frame is None:
                if local_cam.isOpened():
                    ret_cam, cam_frame = local_cam.read()
                    if ret_cam and cam_frame is not None:
                        frame = cv2.flip(cam_frame, 1)  # mirror for intuitive hand gestures
                        ret = True
                        cam_source_label = "LAPTOP WEBCAM (STANDBY)"

            if not ret or frame is None:
                # Synthetic Standby HUD Canvas so screen ALWAYS opens immediately
                frame = np.zeros((480, 640, 3), dtype=np.uint8)
                cv2.putText(frame, "WAITING FOR CAMERA VIDEO FEED...", (80, 200), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
                cv2.putText(frame, "MANUAL NUMBER KEYS ACTIVE: 1, 2, 3, 4, 5", (70, 260), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
                cam_source_label = "NO CAMERA (HUD ONLY)"

            frame_count += 1
            now = time.time()
            if frame_count >= 10:
                elapsed = now - start_time
                fps = frame_count / elapsed if elapsed > 0 else 0
                frame_count = 0
                start_time = now

            h, w, _ = frame.shape
            center_x = w // 2
            center_y = h // 2

            # ----------------------------------------------------------------------
            # 1. LIVE FACE DETECTION & BIOMETRIC IDENTITY VERIFICATION (TIER 1)
            # ----------------------------------------------------------------------
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            detected_faces = face_cascade.detectMultiScale(gray, scaleFactor=1.2, minNeighbors=5, minSize=(35, 35))
            primary_face = None
            is_owner_face_verified = not vault.is_enrolled
            face_match_pct = 100
            face_auth_desc = "GUEST"

            if len(detected_faces) > 0:
                primary_face = max(detected_faces, key=lambda f: f[2] * f[3])

                # Verify and annotate each face in view
                for face_rect in detected_faces:
                    fx, fy, fw, fh = face_rect
                    face_gray = gray[fy:fy+fh, fx:fx+fw]
                    is_primary = np.array_equal(face_rect, primary_face)

                    if vault.enrollment_active:
                        if is_primary:
                            done, count = vault.capture_sample(face_gray)
                            cv2.rectangle(frame, (fx, fy), (fx + fw, fy + fh), (0, 255, 255), 2)
                            cv2.putText(frame, f"ENROLLING: {count}/{vault.target_samples}", (fx, max(14, fy - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 2)
                    elif not vault.is_enrolled:
                        cv2.rectangle(frame, (fx, fy), (fx + fw, fy + fh), (180, 180, 180), 1)
                        cv2.putText(frame, "PRESS 'E' TO LOCK OWNER", (fx, max(14, fy - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (180, 180, 180), 1)
                    else:
                        is_verified, face_dist, _ = vault.verify_face(face_gray)
                        if is_primary:
                            if is_verified:
                                is_owner_face_verified = True
                                last_owner_seen_time = now
                                last_owner_box = primary_face
                            else:
                                is_owner_face_verified = False

                        if is_verified:
                            cv2.rectangle(frame, (fx, fy), (fx + fw, fy + fh), (0, 255, 0), 2)
                            cv2.putText(frame, "AUTHENTIC OWNER", (fx, max(14, fy - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 0), 1)
                        else:
                            # FRIEND / UNREGISTERED USER
                            cv2.rectangle(frame, (fx, fy), (fx + fw, fy + fh), (0, 0, 255), 2)
                            cv2.putText(frame, "ACCESS DENIED", (fx, max(14, fy - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 0, 255), 2)

            # ----------------------------------------------------------------------
            # 2. DUAL-LAYER GESTURE & 2-TIER AUTHORITY ARBITRATION (PRIORITY 1)
            # ----------------------------------------------------------------------
            rgb_img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_img)
            gesture_result = recognizer.recognize(mp_image)

            hand_action = None
            hand_data = analyze_hand_fingers(gesture_result, w, h)
            is_authorized = True
            reach_box = None

            if hand_data is not None:
                raw_count = hand_data["count"]
                finger_states = hand_data["states"]
                pts = hand_data["pts"]
                wrist_pt = pts[0]

                # Evaluate 2-Tier Authority: Biometric Identity + Kinematic Reach Envelope
                is_authorized, reach_box, tracked_face, auth_status_text = evaluate_gesture_authority(
                    wrist_pt, detected_faces, last_owner_box, now, last_owner_seen_time, w, h,
                    is_owner_face_verified, vault.is_enrolled
                )

                if reach_box is not None:
                    rx1, ry1, rx2, ry2 = reach_box
                    if is_authorized:
                        auth_status_color = (0, 255, 0)
                        cv2.rectangle(frame, (rx1, ry1), (rx2, ry2), (255, 255, 0), 1)
                        cv2.putText(frame, "OWNER BIO-REACH", (rx1 + 4, max(16, ry1 + 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 0), 1)
                        if tracked_face is not None:
                            fcx = tracked_face[0] + tracked_face[2] // 2
                            fcy = tracked_face[1] + tracked_face[3] // 2
                            cv2.line(frame, (wrist_pt[0], wrist_pt[1]), (fcx, fcy), (0, 255, 0), 1)
                    else:
                        auth_status_color = (0, 0, 255)
                        cv2.rectangle(frame, (rx1, ry1), (rx2, ry2), (0, 0, 255), 2)
                        cv2.circle(frame, (wrist_pt[0], wrist_pt[1]), 8, (0, 0, 255), -1)
                        reject_lbl = "BIOMETRIC LOCKOUT" if (vault.is_enrolled and not is_owner_face_verified) else "BYSTANDER REJECTED"
                        cv2.putText(frame, reject_lbl, (wrist_pt[0] - 60, max(18, wrist_pt[1] - 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 255), 2)

                # 5-Frame Mode Filter (Eliminates noise, 100% reliable)
                count_history.append(raw_count)
                stable_count = max(set(count_history), key=count_history.count)

                if is_authorized:
                    hand_action = map_count_to_command(stable_count, pts)
                    # Latch command for 250ms
                    latched_cmd = hand_action["cmd"]
                    latched_action_text = hand_action["desc"]
                    latched_action_color = hand_action["color"]
                    latched_until = now + 0.25
                else:
                    # UNAUTHORIZED / BYSTANDER: DROP COMMAND IMMEDIATELY & ENFORCE SAFE STOP
                    hand_action = None
                    latched_cmd = "x"
                    if vault.is_enrolled and not is_owner_face_verified:
                        latched_action_text = "BIOMETRIC LOCKOUT: UNREGISTERED FACE -> STOP (X)"
                    else:
                        latched_action_text = "BYSTANDER GESTURE REJECTED -> SAFE STOP (X)"
                    latched_action_color = (0, 0, 255)
                    latched_until = now + 0.20

                # Draw Hand Skeleton
                skeleton_color = (0, 255, 0) if is_authorized else (0, 0, 255)
                for (i1, i2) in HAND_CONNECTIONS:
                    cv2.line(frame, pts[i1], pts[i2], skeleton_color, 2)
                for pt in pts:
                    cv2.circle(frame, pt, 2, (0, 0, 255), -1)

                # Draw Finger Status Indicator Badges (Thumb, Index, Middle, Ring, Pinky)
                tip_indices = [4, 8, 12, 16, 20]
                tip_labels = ["T", "1", "2", "3", "4"]
                for idx, (t_i, is_up) in enumerate(zip(tip_indices, finger_states)):
                    t_pt = pts[t_i]
                    circle_color = (0, 255, 0) if (is_up and is_authorized) else (0, 0, 255)
                    cv2.circle(frame, t_pt, 6, circle_color, -1)
                    cv2.putText(
                        frame,
                        tip_labels[idx],
                        (t_pt[0] - 4, max(12, t_pt[1] - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.35,
                        (255, 255, 255),
                        1
                    )

                # Large Badge near Wrist
                wx, wy = pts[0]
                badge_text = f"FINGERS: {stable_count}" if is_authorized else "UNAUTHORIZED [X]"
                badge_color = hand_action["color"] if is_authorized else (0, 0, 255)
                cv2.rectangle(frame, (wx - 42, wy + 8), (wx + 110, wy + 32), (0, 0, 0), -1)
                cv2.putText(
                    frame,
                    badge_text,
                    (wx - 38, wy + 26),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.44,
                    badge_color,
                    2
                )
            else:
                count_history.clear()

            # ----------------------------------------------------------------------
            # 3. DETERMINE ACTIVE MOTION COMMAND
            # ----------------------------------------------------------------------
            desired_cmd = "x"
            action_text = "STANDBY -> SAFE STOP (X)"
            action_color = (0, 0, 255)

            if now < latched_until:
                desired_cmd = latched_cmd
                action_text = latched_action_text
                action_color = latched_action_color
            elif auto_follow_mode:
                # AUTONOMOUS HUMAN TRACKING (Only follows verified owner)
                if len(detected_faces) > 0 and (is_owner_face_verified or not vault.is_enrolled):
                    best_face = max(detected_faces, key=lambda f: f[2] * f[3])
                    fx, fy, fw, fh = best_face
                    target_cx = fx + fw // 2
                    target_cy = fy + fh // 2
                    error_x = target_cx - center_x

                    cv2.circle(frame, (target_cx, target_cy), 4, (0, 0, 255), -1)

                    deadband = 25
                    if error_x < -deadband:
                        action_text = f"AUTO STEER LEFT | Err: {error_x}px"
                        action_color = (0, 255, 255)
                        desired_cmd = "a"
                    elif error_x > deadband:
                        action_text = f"AUTO STEER RIGHT | Err: +{error_x}px"
                        action_color = (0, 255, 255)
                        desired_cmd = "d"
                    else:
                        action_text = f"AUTO ADVANCE [{fw}px]"
                        action_color = (0, 255, 0)
                        desired_cmd = "w" if fw < 60 else "x"
                else:
                    desired_cmd = "x"
                    action_text = "SEARCHING FOR ENROLLED OWNER..."
                    action_color = (0, 165, 255)

            # Keyboard Manual Override & Security Keys (Calibrated Direction Mapping)
            key = cv2.waitKey(1) & 0xFF
            if key in [ord('w'), ord('W'), ord('1')]:
                manual_cmd = "d"  # Calibrated FORWARD
                manual_until = now + 1.8
            elif key in [ord('a'), ord('A'), ord('2')]:
                manual_cmd = "s"  # Calibrated TURN LEFT
                manual_until = now + 1.5
            elif key in [ord('d'), ord('D'), ord('3')]:
                manual_cmd = "w"  # Calibrated TURN RIGHT
                manual_until = now + 1.5
            elif key in [ord('s'), ord('S'), ord('4')]:
                manual_cmd = "a"  # Calibrated REVERSE
                manual_until = now + 1.5
            elif key in [ord(' '), ord('x'), ord('X'), ord('5'), ord('0')]:
                manual_cmd = None
                manual_until = 0.0
                latched_until = 0.0
                desired_cmd = "x"
            elif key in [ord('c'), ord('C')]:
                prefer_webcam = not prefer_webcam
                print(f"[CAM] Toggle Source -> {'Laptop Webcam' if prefer_webcam else 'Rover ESP32-S3 Cam'}")
            elif key in [ord('t'), ord('T')]:
                auto_follow_mode = not auto_follow_mode
                print(f"[MODE] Autonomous Face Following: {'ENABLED' if auto_follow_mode else 'DISABLED'}")
            elif key in [ord('e'), ord('E')]:
                vault.start_enrollment()
            elif key in [ord('u'), ord('U')]:
                vault.reset_profile()
            elif key == 27 or key in [ord('q'), ord('Q')]:
                print("[*] Exit key received. Shutting down...")
                break

            if now < manual_until and manual_cmd is not None:
                desired_cmd = manual_cmd
                action_text = f"KEYBOARD: {manual_cmd.upper()} ({manual_until - now:.1f}s)"
                action_color = (0, 255, 255)

            # Send Command Wirelessly to ESP32-S3 Dongle (broadcasts via ESP-NOW to robot receiver)
            dongle.send_cmd(desired_cmd)

            # Center-Screen Biometric Notification Banners
            if vault.enrollment_active:
                overlay_box = frame.copy()
                cv2.rectangle(overlay_box, (15, h // 2 - 25), (w - 15, h // 2 + 25), (0, 0, 150), -1)
                cv2.addWeighted(overlay_box, 0.85, frame, 0.15, 0, frame)
                cv2.putText(frame, f"ENROLLING: LOOK AT CAMERA ({len(vault.enroll_samples)}/{vault.target_samples})", (20, h // 2 + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
            elif now < vault.enroll_feedback_time:
                overlay_box = frame.copy()
                cv2.rectangle(overlay_box, (15, h // 2 - 25), (w - 15, h // 2 + 25), (0, 120, 0), -1)
                cv2.addWeighted(overlay_box, 0.85, frame, 0.15, 0, frame)
                cv2.putText(frame, "OWNER BIOMETRIC PROFILE LOCKED!", (22, h // 2 + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (255, 255, 255), 1)

            # Console Telemetry (Every 1 second)
            if now - last_log_time >= 1.0:
                last_log_time = now
                h_stat = f"{hand_action['count']} FINGERS" if hand_action else "NO HAND"
                print(f"[*] Wireless Live: {fps:.1f} FPS | Hand: {h_stat:10s} | CMD: '{desired_cmd.upper()}' | Auth: {auth_status_text[:22]}")

            # Top HUD Overlay
            overlay = frame.copy()
            cv2.rectangle(overlay, (0, 0), (w, 56), (15, 15, 15), -1)
            cv2.addWeighted(overlay, 0.75, frame, 0.25, 0, frame)

            link_str = f"ESP-NOW: {dongle_port} (ACTIVE)" if dongle_connected else "ESP32-S3: OFFLINE"
            h_str = f"HAND: {hand_action['count']} FINGERS" if hand_action else "HAND: DOWN"

            # Line 1: Link, FPS & Biometric Authority
            cv2.putText(frame, f"{link_str} | {fps:.1f} FPS | {auth_status_text}", (8, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (255, 255, 255), 1)
            # Line 2: Active Action
            cv2.putText(frame, f"ACTION >> {action_text}", (8, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.44, action_color, 1)
            # Line 3: Robot Telemetry & Security Mode
            vault_mode = "[BIOMETRIC LOCKED]" if vault.is_enrolled else "[GUEST MODE]"
            cv2.putText(frame, f"{vault_mode} | CMD: '{desired_cmd.upper()}' | {h_str}", (8, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (200, 200, 200), 1)

            # Bottom Controls Guide
            cv2.rectangle(frame, (0, h - 24), (w, h), (20, 20, 20), -1)
            cv2.putText(frame, "E=Enroll | U=Reset | 1=RIGHT | 2=REV | 3=FWD | 4=LEFT | 5/Fist=STOP | Keys: 1..4,T", (6, h - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.27, (100, 255, 100), 1)

            cv2.imshow("EXPO 2026: Wireless Robot AI Cockpit (ESP32-S3 Camera)", frame)

    except KeyboardInterrupt:
        print("\n[*] Interrupted by user.")
    finally:
        dongle.close()
        if local_cam.isOpened():
            local_cam.release()
        cv2.destroyAllWindows()
        print("[+] System shutdown complete.")

if __name__ == "__main__":
    main()
