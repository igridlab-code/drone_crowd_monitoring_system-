"""
Drone Fall Monitor with Seeed Studio XIAO ESP32-S3 Sense.
ULTRA-FAST version using YOLOv8n + cv2.VideoCapture.
FORCED CPU MODE to avoid GPU compatibility issues.
"""

import json
import math
import os
import socket
import time
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np

# Force CPU mode for PyTorch/Ultralytics to avoid GPU compatibility issues
os.environ["CUDA_VISIBLE_DEVICES"] = ""
import torch
torch.set_num_threads(2)  # Limit CPU threads for stability


# ==================== CONFIGURATION ====================
XIAO_IP = "192.168.7.191"
SENSOR_PORT = 8080

# Use OpenCV's native HTTP capture - MUCH faster than manual urllib
CAMERA_URLS = [
    f"http://{XIAO_IP}/stream",      # MJPEG stream (best)
    f"http://{XIAO_IP}:81/stream",    # Alternative port
    f"http://{XIAO_IP}/cam.mjpeg",   # Alternative endpoint
]

# Detection settings
DETECT_EVERY_N_FRAMES = 3      # Run YOLO every 3rd frame
YOLO_CONFIDENCE = 0.5          # Minimum confidence for person
YOLO_IMGSZ = 320               # Smaller = faster (320, 416, or 640)

# Fall detection thresholds
FALL_PITCH_THRESHOLD = -45.0
FALL_ROLL_THRESHOLD = -45.0
FREE_FALL_ACCEL_THRESHOLD = 2.0


def get_status_info(data: Dict[str, Any]) -> Tuple[str, Tuple[int, int, int], str]:
    fall = bool(data.get("fall", 0))
    ff = bool(data.get("ff", 0))
    if fall:
        return "FALL DETECTED", (0, 0, 255), "FALL DETECTED"
    if ff:
        return "FREE FALL", (0, 165, 255), "FREE FALL"
    return "SAFE", (0, 255, 0), "SAFE"


def detect_fall_from_imu(data: Dict[str, Any]) -> Dict[str, Any]:
    ax = data.get("ax", 0)
    ay = data.get("ay", 0)
    az = data.get("az", 9.81)
    pitch = data.get("pitch", 0)
    roll = data.get("roll", 0)
    total_accel = math.sqrt(ax**2 + ay**2 + az**2)
    is_free_fall = total_accel < FREE_FALL_ACCEL_THRESHOLD
    is_fall = (pitch < FALL_PITCH_THRESHOLD) or (roll < FALL_ROLL_THRESHOLD)
    data["fall"] = 1 if is_fall else 0
    data["ff"] = 1 if is_free_fall else 0
    data["total_accel"] = total_accel
    return data


def draw_overlay(frame: np.ndarray, data: Dict[str, Any], fps: float, detect_fps: float,
                 detections: list, frame_count: int) -> np.ndarray:
    h, w = frame.shape[:2]
    status_text, color, label = get_status_info(data)

    # Draw YOLO detections (persistent for skipped frames)
    for det in detections:
        x1, y1, x2, y2, conf = det
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(frame, f"Person {conf:.2f}", (x1, max(y1 - 8, 8)),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

    if len(detections) == 0:
        box_w = int(w * 0.32)
        box_h = int(h * 0.58)
        x = int((w - box_w) / 2)
        y = int((h - box_h) / 2)
        cv2.rectangle(frame, (x, y), (x + box_w, y + box_h), color, 2)
        cv2.putText(frame, "No person detected", (x, max(y - 8, 8)),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

    cv2.putText(frame, label, (20, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
    mode_str = "SIM" if bool(data.get("sim", 0)) else "REAL"
    cv2.putText(frame, f"Mode: {mode_str}", (20, 70),
               cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

    pitch = data.get("pitch", 0)
    roll = data.get("roll", 0)
    alt = data.get("alt", -1)
    total_accel = data.get("total_accel", 9.81)

    cv2.putText(frame, f"Pitch: {pitch:5.1f}deg  Roll: {roll:5.1f}deg  Alt: {alt:6.1f}",
               (20, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    cv2.putText(frame, f"Accel: {total_accel:5.2f} m/s2", (20, 135),
               cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 2)
    cv2.putText(frame, f"FPS: {fps:.1f} | Detect: {detect_fps:.1f} | Frame: {frame_count}",
               (20, 165), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 2)
    cv2.putText(frame, "Press q to quit", (20, h - 20),
               cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 2)
    cv2.rectangle(frame, (10, 10), (w - 10, h - 10), color, 2)
    return frame


def connect_camera() -> cv2.VideoCapture:
    """Connect to XIAO camera using OpenCV VideoCapture (fast native HTTP support)."""
    for url in CAMERA_URLS:
        print(f"Trying camera URL: {url}")
        cap = cv2.VideoCapture(url)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # Minimize buffer lag

        time.sleep(0.5)

        if cap.isOpened():
            print(f"Camera connected! Resolution: {int(cap.get(3))}x{int(cap.get(4))}")
            return cap
        cap.release()

    print("WARNING: Could not connect to any camera URL. Check XIAO IP and stream endpoint.")
    return cv2.VideoCapture()


def connect_sensor_socket(ip: str, port: int) -> Optional[socket.socket]:
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(5)
        sock.connect((ip, port))
        print(f"Connected to sensor socket at {ip}:{port}")
        return sock
    except Exception as e:
        print(f"Sensor socket connection failed: {e}")
        return None


def read_sensor_data(sock: socket.socket) -> Optional[Dict[str, Any]]:
    try:
        sock.settimeout(0.1)
        line = b''
        while True:
            chunk = sock.recv(1)
            if not chunk:
                return None
            if chunk == b'\n':
                break
            line += chunk
        data = json.loads(line.decode('utf-8').strip())
        return data
    except (socket.timeout, json.JSONDecodeError):
        return None
    except Exception as e:
        print(f"Sensor read error: {e}")
        return None


def simulate_fall_data(data: Dict[str, Any], frame_count: int) -> Dict[str, Any]:
    phase = frame_count % 400
    if phase < 100:
        pitch = -2 + (phase * 0.1) % 4
        roll = -1 + (phase * 0.15) % 3
        ax, ay, az = 0.1, 0.1, 9.8
        alt = 200.0 - phase * 0.1
    elif phase < 130:
        progress = (phase - 100) / 30.0
        pitch = -5 - progress * 40
        roll = -3 - progress * 25
        ax = 0.5 + progress * 2
        ay = 0.3 + progress * 1.5
        az = 9.8 - progress * 3
        alt = 190.0 - (phase - 100) * 2
    elif phase < 160:
        progress = (phase - 130) / 30.0
        pitch = -45 - progress * 60
        roll = -28 - progress * 50
        ax = 2.5 + progress * 3
        ay = 1.8 + progress * 2
        az = 6.8 - progress * 5
        alt = 130.0 - (phase - 130) * 4
    else:
        progress = min((phase - 160) / 40.0, 1.0)
        pitch = -105 + progress * 100
        roll = -78 + progress * 75
        ax = 5.5 - progress * 4
        ay = 3.8 - progress * 3
        az = 1.8 + progress * 8
        alt = max(10.0, 10.0 + (phase - 160) * 0.5)

    data.update({"pitch": pitch, "roll": roll, "ax": ax, "ay": ay, "az": az,
                 "alt": alt, "t": int(time.time() * 1000) % 100000, "sim": 1})
    return detect_fall_from_imu(data)


def main() -> None:
    print(f"Connecting to XIAO ESP32-S3 at {XIAO_IP}...")
    print(f"YOLOv8n detection every {DETECT_EVERY_N_FRAMES} frames at imgsz={YOLO_IMGSZ}")
    print("CPU mode forced (GPU disabled for compatibility)")

    # Install ultralytics if needed
    try:
        from ultralytics import YOLO
    except ImportError:
        print("Installing ultralytics...")
        import subprocess
        subprocess.check_call(["pip", "install", "ultralytics", "-q"])
        from ultralytics import YOLO
        print("ultralytics installed!")

    # Load YOLOv8n with CPU forced
    print("Loading YOLOv8n person detector (CPU mode)...")
    model = YOLO("yolov8n.pt")
    # Force CPU - this avoids GPU compatibility issues
    model.to('cpu')
    print("YOLOv8n ready on CPU!")

    # Connect camera (OpenCV native - FAST)
    cap = connect_camera()

    # Connect sensor
    sensor_sock = connect_sensor_socket(XIAO_IP, SENSOR_PORT)

    print("=" * 50)
    print("DRONE FALL MONITOR - XIAO ESP32-S3 (ULTRA-FAST CPU)")
    print("Press q to quit")
    print("=" * 50)

    data: Dict[str, Any] = {}
    frame_count = 0
    has_real_sensor = False
    last_detections = []

    # FPS tracking
    fps_start = time.time()
    fps_frames = 0
    display_fps = 0.0
    detect_fps = 0.0

    try:
        while True:
            frame_count += 1

            # --- Read sensor data ---
            if sensor_sock:
                new_data = read_sensor_data(sensor_sock)
                if new_data:
                    has_real_sensor = True
                    data = detect_fall_from_imu(new_data)

            if not has_real_sensor:
                data = simulate_fall_data(data, frame_count)

            # --- Fetch camera frame (FAST - OpenCV native) ---
            ret, frame = cap.read()
            if not ret or frame is None:
                frame = np.zeros((480, 640, 3), dtype=np.uint8)
                cv2.putText(frame, "Camera stream not available", (50, 240),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            # --- Person detection with YOLOv8n (every Nth frame, CPU forced) ---
            if frame_count % DETECT_EVERY_N_FRAMES == 0:
                detect_start = time.time()
                # device='cpu' ensures no GPU is used
                results = model(frame, imgsz=YOLO_IMGSZ, verbose=False, classes=[0], device='cpu')

                # Extract detections
                last_detections = []
                for r in results:
                    boxes = r.boxes
                    for box in boxes:
                        x1, y1, x2, y2 = map(int, box.xyxy[0])
                        conf = float(box.conf[0])
                        if conf > YOLO_CONFIDENCE:
                            last_detections.append((x1, y1, x2, y2, conf))

                detect_time = time.time() - detect_start
                detect_fps = 1.0 / detect_time if detect_time > 0 else 0

            # --- Draw overlay with persistent detections ---
            frame = draw_overlay(frame, data, display_fps, detect_fps, last_detections, frame_count)
            cv2.imshow("Drone Fall Monitor - XIAO", frame)

            if cv2.waitKey(1) & 0xFF == ord("q"):
                break

            # --- FPS calculation ---
            fps_frames += 1
            if time.time() - fps_start >= 1.0:
                display_fps = fps_frames / (time.time() - fps_start)
                fps_frames = 0
                fps_start = time.time()

            # Status print every 30 frames
            if frame_count % 30 == 0:
                pitch = data.get("pitch", 0)
                roll = data.get("roll", 0)
                fall = data.get("fall", 0)
                ff = data.get("ff", 0)
                status = "FALL!" if fall else ("FREE FALL" if ff else "OK")
                mode = "REAL" if has_real_sensor else "SIM"
                print(f"\r[{mode}] FPS:{display_fps:5.1f} D:{detect_fps:5.1f} | P:{pitch:6.1f} R:{roll:6.1f} | {status}", end="")

    except KeyboardInterrupt:
        print("\n\nStopped by user.")
    finally:
        cap.release()
        cv2.destroyAllWindows()
        if sensor_sock:
            sensor_sock.close()
        print("Disconnected.")


if __name__ == "__main__":
    main()