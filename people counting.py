import cv2
from ultralytics import YOLO
import torch

# ============================================================
# FIX: Force CPU mode - RTX 5070 (sm_120) not supported by current PyTorch
# Remove these 2 lines after upgrading PyTorch to CUDA 12.8+
# ============================================================
torch.cuda.is_available = lambda: False
device = 'cpu'

# ============================================================
# ESP32-CAM / XIAO ESP32S3 Sense IP Camera Stream
# ============================================================
ESP32_IP = "192.168.7.142"  # Your ESP32 camera IP address
STREAM_URL = f"http://{ESP32_IP}/stream"  # MJPEG stream endpoint

print(f"Connecting to camera stream at: {STREAM_URL}")

# Open the IP camera stream
cap = cv2.VideoCapture(STREAM_URL)

# Check if stream opened successfully
if not cap.isOpened():
    print("ERROR: Cannot open camera stream!")
    print("Check:")
    print(f"1. Is the ESP32 running at {ESP32_IP}?")
    print("2. Is your computer on the same WiFi network?")
    print("3. Try opening http://" + ESP32_IP + " in your browser first")
    exit()

print("Camera stream connected!")

# Load YOLOv8 model
print("Loading YOLO model...")
model = YOLO("yolov8n.pt")
print(f"Using device: {device}")

# Person counter
person_count = 0
frame_count = 0

while True:
    ret, frame = cap.read()
    if not ret:
        print("Failed to capture frame from stream")
        # Try to reconnect
        cap.release()
        cap = cv2.VideoCapture(STREAM_URL)
        continue

    frame_count += 1
    if frame_count % 30 == 0:
        print(f"Processing frame {frame_count}...")

    # Run YOLO inference (CPU mode)
    results = model(frame, conf=0.4, verbose=False, device=device)

    # Count persons in current frame
    current_count = 0
    annotated_frame = frame.copy()

    for result in results:
        boxes = result.boxes
        for box in boxes:
            cls = int(box.cls[0])
            # Class 0 = person in COCO dataset
            if cls == 0:
                current_count += 1
                # Draw bounding box
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                cv2.rectangle(annotated_frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(annotated_frame, "Person", (x1, y1 - 10),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

    person_count = current_count

    # Display count on frame
    cv2.putText(annotated_frame, f"Count: {person_count}", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)

    # Show the frame
    cv2.imshow("Drone Crowd Monitoring - IP Camera", annotated_frame)

    # Press 'q' to quit
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# Cleanup
cap.release()
cv2.destroyAllWindows()
print("Program ended")