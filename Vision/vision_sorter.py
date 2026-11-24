import cv2
import numpy as np
import serial
import time

# --- 1. SERIAL SETUP ---
SERIAL_PORT = '/dev/ttyACM0'  # Adjust to /dev/ttyUSB0 if needed
BAUD_RATE = 115200

try:
    arduino = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
    time.sleep(2)  # Wait for Arduino auto-reset
    print(f"[INFO] Connected to Arduino on {SERIAL_PORT}")
except Exception as e:
    print(f"[WARN] Arduino not connected: {e}. Running in simulation mode.")
    arduino = None

# --- 2. HSV COLOR THRESHOLDS (Adjust for your lighting) ---
# Format: [Lower HSV, Upper HSV]
COLOR_RANGES = {
    'RED': [
        (np.array([0, 120, 70]), np.array([10, 255, 255])),     # Lower Red
        (np.array([170, 120, 70]), np.array([180, 255, 255]))   # Upper Red
    ],
    'BLUE': [
        (np.array([100, 150, 70]), np.array([140, 255, 255]))
    ]
}

# --- 3. VISION PARAMETERS ---
PICK_ZONE_RECT = (220, 140, 200, 200) # (x, y, w, h) Central 1-inch box location
STABILITY_FRAMES = 15                  # Box must stay steady for 15 frames (~0.5s)
CAMERA_INDEX = 1                       # 0 = first camera, 1 = second camera

cap = cv2.VideoCapture(CAMERA_INDEX)
if not cap.isOpened():
    raise RuntimeError(
        f"Could not open camera index {CAMERA_INDEX}. "
        "Try CAMERA_INDEX = 0 or another available index."
    )
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

robot_busy = False
stable_counter = 0
current_detected_color = None

print("[INFO] Vision Pipeline Ready. Press 'q' to quit.")

while True:
    ret, frame = cap.read()
    if not ret:
        break

    # Read Handshake from Arduino
    if arduino and arduino.in_waiting > 0:
        response = arduino.readline().decode('utf-8').strip()
        if response == "READY":
            robot_busy = False
            print("[STATUS] Robot finished sorting. Ready for next cube.")

    # Define Pick Zone (ROI)
    zx, zy, zw, zh = PICK_ZONE_RECT
    roi = frame[zy:zy+zh, zx:zx+zw]
    hsv_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

    detected_color = "NONE"

    if not robot_busy:
        # Check RED
        mask_red1 = cv2.inRange(hsv_roi, COLOR_RANGES['RED'][0][0], COLOR_RANGES['RED'][0][1])
        mask_red2 = cv2.inRange(hsv_roi, COLOR_RANGES['RED'][1][0], COLOR_RANGES['RED'][1][1])
        mask_red = mask_red1 | mask_red2
        
        # Check BLUE
        mask_blue = cv2.inRange(hsv_roi, COLOR_RANGES['BLUE'][0][0], COLOR_RANGES['BLUE'][0][1])

        red_pixels = cv2.countNonZero(mask_red)
        blue_pixels = cv2.countNonZero(mask_blue)

        # Trigger Threshold (~15% of ROI filled with color)
        min_pixel_count = (zw * zh) * 0.15

        if red_pixels > min_pixel_count and red_pixels > blue_pixels:
            detected_color = "RED"
        elif blue_pixels > min_pixel_count and blue_pixels > red_pixels:
            detected_color = "BLUE"

        # Stability Checking
        if detected_color != "NONE" and detected_color == current_detected_color:
            stable_counter += 1
        else:
            stable_counter = 0
            current_detected_color = detected_color

        # Send Trigger to Arduino
        if stable_counter >= STABILITY_FRAMES:
            cmd = '1' if current_detected_color == "RED" else '2'
            print(f"[ACTION] Triggering Sorting for {current_detected_color} (Command '{cmd}')")
            
            if arduino:
                arduino.write(f"{cmd}\n".encode('utf-8'))
            
            robot_busy = True
            stable_counter = 0

    # Draw Visualization UI
    color_box = (0, 0, 255) if detected_color == "RED" else (255, 0, 0) if detected_color == "BLUE" else (0, 255, 0)
    if robot_busy:
        color_box = (100, 100, 100) # Gray out when busy

    cv2.rectangle(frame, (zx, zy), (zx+zw, zy+zh), color_box, 2)
    
    status_text = f"Status: BUSY" if robot_busy else f"Detected: {detected_color}"
    cv2.putText(frame, status_text, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color_box, 2)
    cv2.putText(frame, "Place 1-inch Cube in Box", (zx, zy - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    cv2.imshow("Thumb-E Vision Sorter", frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()