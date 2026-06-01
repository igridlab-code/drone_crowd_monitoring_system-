import cv2
url="http://192.168.7.226:81/stream"
cap=cv2.VideoCapture(url)
while True:
    ret,frame=cap.read()
    if not ret:
        print("Failed to connect")
        break
    cv2.imshow("ESP32 CAM",frame)
    if cv2.waitKey(1) == 27:
        break
cap.release()
cv2.destroyAllWindows()