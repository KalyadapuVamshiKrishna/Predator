import cv2
import numpy as np
from ultralytics import YOLO
import supervision as sv
from flight_controller import FlightController
from kinematics import KinematicsSolver

# ==========================================
# 1. INITIALIZE MODULES
# ==========================================
drone = FlightController(connection_string='udpin:127.0.0.1:14552')
solver = KinematicsSolver()
model = YOLO("yolov8n.pt") 
cap = cv2.VideoCapture(0)

# --- VISUAL ANNOTATORS ---
# This is what draws the boxes and IDs on the screen so you can see the AI working
box_annotator = sv.BoxAnnotator(thickness=2)
label_annotator = sv.LabelAnnotator(text_thickness=2, text_scale=0.5)

# ==========================================
# 2. UI & STATE VARIABLES
# ==========================================
SYSTEM_STATE = "SCANNING"
TARGET_ID = None
TARGET_LAT, TARGET_LON = 0.0, 0.0
drawing, attempt_lock = False, False
start_pt, end_pt, user_box = (-1, -1), (-1, -1), None
FRAMES_LOST = 0
MAX_COASTING_FRAMES = 60 

def mouse_callback(event, x, y, flags, param):
    global drawing, start_pt, end_pt, attempt_lock, user_box
    if event == cv2.EVENT_LBUTTONDOWN:
        drawing, start_pt = True, (x, y)
    elif event == cv2.EVENT_MOUSEMOVE:
        if drawing: end_pt = (x, y)
    elif event == cv2.EVENT_LBUTTONUP:
        drawing, end_pt = False, (x, y)
        x1, y1, x2, y2 = min(start_pt[0], end_pt[0]), min(start_pt[1], end_pt[1]), max(start_pt[0], end_pt[0]), max(start_pt[1], end_pt[1])
        if x2 - x1 > 10 and y2 - y1 > 10:
            user_box, attempt_lock = [x1, y1, x2, y2], True

cv2.namedWindow("Autonomous Targeting System")
cv2.setMouseCallback("Autonomous Targeting System", mouse_callback)

def compute_iou(box1, box2):
    x1, y1, x2, y2 = max(box1[0], box2[0]), max(box1[1], box2[1]), min(box1[2], box2[2]), min(box1[3], box2[3])
    intersection = max(0, x2 - x1) * max(0, y2 - y1)
    union = ((box1[2]-box1[0])*(box1[3]-box1[1])) + ((box2[2]-box2[0])*(box2[3]-box2[1])) - intersection
    return intersection / union if union > 0 else 0

def draw_tactical_hud(frame, state, t_lat, t_lon, alt, hdg):
    """Draws the professional military-style overlay."""
    h, w = frame.shape[:2]
    
    # Dark semi-transparent header bar
    overlay = frame.copy()
    cv2.rectangle(overlay, (0, 0), (w, 60), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.6, frame, 0.4, 0, frame)

    # Telemetry Text
    sys_color = (0, 255, 0) if state == "SCANNING" else (0, 0, 255)
    cv2.putText(frame, f"SYS: {state}", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, sys_color, 2)
    cv2.putText(frame, f"ALT: {alt:.1f}m | HDG: {hdg:.1f} DEG", (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    
    if state == "LOCKED" and t_lat != 0.0:
        cv2.putText(frame, f"TGT LAT: {t_lat:.6f}", (w - 250, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        cv2.putText(frame, f"TGT LON: {t_lon:.6f}", (w - 250, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

    # Center Hardware Crosshair
    cx, cy = w // 2, h // 2
    cv2.line(frame, (cx - 20, cy), (cx + 20, cy), (0, 255, 255), 1)
    cv2.line(frame, (cx, cy - 20), (cx, cy + 20), (0, 255, 255), 1)
    
    return frame

# ==========================================
# 3. MAIN EXECUTION LOOP
# ==========================================
print("--- AUTONOMOUS TRACKING ENGAGED ---")

while cap.isOpened():
    ret, frame = cap.read()
    if not ret: break
    
    drone.update_telemetry()
    h, w = frame.shape[:2]

    # AI Inference (with conf=0.15 for stickier tracking)
    results = model.track(frame, persist=True, tracker="bytetrack.yaml", conf=0.15, verbose=False)[0]
    detections = sv.Detections.from_ultralytics(results)

    if SYSTEM_STATE == "SCANNING":
        # --- THE FIX: Draw all YOLO boxes so the operator can see targets ---
        frame = box_annotator.annotate(scene=frame, detections=detections)
        labels = [f"ID: {tracker_id}" for tracker_id in detections.tracker_id] if detections.tracker_id is not None else []
        if labels: frame = label_annotator.annotate(scene=frame, detections=detections, labels=labels)

        # Draw the user's manual selection box
        if drawing: cv2.rectangle(frame, start_pt, end_pt, (255, 255, 255), 2)

        if attempt_lock and detections.tracker_id is not None:
            highest_iou = 0.0
            for i in range(len(detections)):
                iou = compute_iou(user_box, detections.xyxy[i])
                if iou > highest_iou:
                    highest_iou, TARGET_ID = iou, detections.tracker_id[i]
            if TARGET_ID is not None: 
                SYSTEM_STATE = "LOCKED"
                FRAMES_LOST = 0
            attempt_lock = False

    elif SYSTEM_STATE == "LOCKED":
        tgt_det = detections[detections.tracker_id == TARGET_ID] if detections.tracker_id is not None else []
        
        if len(tgt_det) > 0:
            FRAMES_LOST = 0 
            box = tgt_det.xyxy[0]
            cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
            
            # Draw Tactical Red Target Box and Vector Line
            cv2.rectangle(frame, (int(box[0]), int(box[1])), (int(box[2]), int(box[3])), (0, 0, 255), 2)
            cv2.line(frame, (w // 2, h // 2), (int(cx), int(cy)), (0, 0, 255), 1) 
            
            # Kinematics & Flight Control
            if drone.alt > 1.0:
                TARGET_LAT, TARGET_LON = solver.project_pixel_to_gps(
                    cx, cy, w, h, drone.lat, drone.lon, drone.alt, drone.hdg
                )
                drone.send_dynamic_waypoint(TARGET_LAT, TARGET_LON)
                
        else:
            FRAMES_LOST += 1
            cv2.putText(frame, "TARGET OCCLUDED - COASTING", (w // 2 - 150, h // 2 + 50), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2)
            if FRAMES_LOST > MAX_COASTING_FRAMES:
                SYSTEM_STATE, TARGET_ID = "SCANNING", None

    # Apply the Tactical Overlay to every frame
    frame = draw_tactical_hud(frame, SYSTEM_STATE, TARGET_LAT, TARGET_LON, drone.alt, drone.hdg)
    
    cv2.imshow("Autonomous Targeting System", frame)

    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'): break
    elif key == ord('c'): SYSTEM_STATE, TARGET_ID = "SCANNING", None

cap.release()
cv2.destroyAllWindows()