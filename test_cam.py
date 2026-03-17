import cv2

print("Attempting to connect to the laptop webcam (Index 0)...")
cap = cv2.VideoCapture("http://192.168.0.197:4747/video") # 0 is the default laptop webcam

if not cap.isOpened():
    print("❌ CRITICAL ERROR: Python cannot access the camera.")
    print("Possible reasons:")
    print("1. Another app (Zoom, Teams, Discord) is currently using it.")
    print("2. Windows Privacy settings are blocking Python.")
    exit()

print("✅ Camera connected! Window should open. Press 'q' to quit.")

while True:
    ret, frame = cap.read()
    if not ret:
        print("❌ ERROR: Connected to camera, but cannot read frames.")
        break
        
    cv2.imshow("Raw Webcam Feed", frame)
    
    # Press 'q' to quit
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()