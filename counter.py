import cv2
from ultralytics import YOLO

# 1. Load the pre-trained YOLOv8 model (Nano version is fastest for laptops)
model = YOLO("yolov8n.pt") 

# 2. Open the laptop webcam (0 is usually the default camera)
cap = cv2.VideoCapture(0)

while cap.isOpened():
    success, frame = cap.read()
    if not success:
        break

    # 3. Run detection specifically looking for 'person' (class 0 in COCO dataset)
    results = model(frame, classes=0, conf=0.5)

    # 4. Count the number of people detected in this frame
    person_count = len(results[0].boxes)

    # 5. Visualize the results on the frame
    annotated_frame = results[0].plot()
    
    # Write the count on the screen
    cv2.putText(annotated_frame, f"People Count: {person_count}", (50, 50), 
                cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)

    # 6. Display the frame
    cv2.imshow("Crowd Monitoring - Press 'q' to quit", annotated_frame)

    # Break the loop if 'q' is pressed
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()