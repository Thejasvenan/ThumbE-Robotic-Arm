import os
import sys
import time
import cv2
import numpy as np
import serial
import serial.tools.list_ports

# =====================================================================
#                         CONFIGURATION
# =====================================================================
BAUD = 115200
CAMERA_INDEX = 1        # Change to 1 if using an external USB webcam
MIN_BOX_AREA = 3500     # Minimum contour pixel area to count as a box
CONFIRM_FRAMES = 15     # Consecutive frames (~0.5s) needed to confirm color

# HSV Color Ranges (Tune if lab lighting shifts Red/Blue detection)
RED_LOWER_1 = np.array([0, 120, 70])
RED_UPPER_1 = np.array([10, 255, 255])
RED_LOWER_2 = np.array([170, 120, 70])
RED_UPPER_2 = np.array([180, 255, 255])

BLUE_LOWER  = np.array([100, 120, 70])
BLUE_UPPER  = np.array([130, 255, 255])


def find_arduino_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        desc = (p.description or "").lower()
        dev = p.device.lower()
        if ("arduino" in desc or "mega" in desc or "ch340" in desc
                or "ttyacm" in dev or "ttyusb" in dev):
            return p.device
    if ports:
        return ports[0].device
    raise RuntimeError("No Arduino Mega found over USB. Check USB cable and Device Manager.")


def main():
    port = find_arduino_port()
    ser = serial.Serial(port, BAUD, timeout=0.02)
    time.sleep(2.2)  # Wait for Mega auto-reset after serial open
    ser.reset_input_buffer()

    cap = cv2.VideoCapture(CAMERA_INDEX)
    if not cap.isOpened():
        ser.close()
        raise RuntimeError(f"Could not open camera index {CAMERA_INDEX}.")

    has_display = (
        sys.platform.startswith("win")
        or sys.platform == "darwin"
        or os.environ.get("DISPLAY") is not None
    )

    # State synced with Arduino Mega internal SRAM controller
    vision_armed = False
    busy = False
    active_job = None
    last_color = None
    stable_count = 0
    waiting_for_clear = False
    slot_frames = {"RED": 0, "BLUE": 0}
    status_msg = "Press Record+Replay on console to arm Auto Vision"

    print(f"[CONNECTED] {port} @ {BAUD} baud")
    print("[INFO] Teach RED and BLUE paths on the Mega first, then press Record+Replay together.")
    if has_display:
        print("[KEYS] R = Trigger RED | B = Trigger BLUE | V = Toggle Vision | X = Abort | Q = Quit")

    try:
        while True:
            # 1. Read all pending status lines from Arduino Mega
            while ser.in_waiting:
                raw = ser.readline()
                if not raw:
                    break
                line = raw.decode("ascii", errors="ignore").strip()
                if not line:
                    continue

                print(f"[MEGA] {line}")

                if line == "VISION_ON":
                    vision_armed = True
                    waiting_for_clear = False
                    stable_count = 0
                    status_msg = "AUTO VISION ARMED - Waiting for RED/BLUE box"

                elif line == "VISION_OFF":
                    vision_armed = False
                    busy = False
                    active_job = None
                    status_msg = "AUTO VISION OFF (Manual / Teach Mode)"

                elif line.startswith("REC_SAVED:"):
                    # Example: REC_SAVED:RED,FRAMES=84
                    try:
                        payload = line.split(":", 1)[1]
                        parts = payload.split(",")
                        slot = parts[0].strip()
                        frames = int(parts[1].split("=")[1])
                        if slot in slot_frames:
                            slot_frames[slot] = frames
                            status_msg = f"Saved {slot} teach path ({frames} frames)"
                    except (IndexError, ValueError):
                        pass

                elif line.startswith("PREPLAY:"):
                    busy = True
                    active_job = line.split(":", 1)[1].strip()
                    status_msg = f"Moving to {active_job} start pose..."

                elif line == "PLAYING":
                    busy = True
                    status_msg = f"Replaying {active_job or ''} teach path..."

                elif line == "DONE":
                    busy = False
                    active_job = None
                    status_msg = (
                        "AUTO VISION ARMED - Waiting for next box"
                        if vision_armed
                        else "Playback complete (Re-sync Master pots)"
                    )

                elif line == "ABORTED":
                    busy = False
                    active_job = None
                    vision_armed = False  # Mega returns to MODE_IDLE on abort
                    status_msg = "ABORTED - Returned to Idle"

                elif line.startswith("ERR:EMPTY_"):
                    busy = False
                    active_job = None
                    empty_slot = line.split("_", 1)[1]
                    status_msg = f"ERROR: {empty_slot} memory slot is empty! Record it first."

            # 2. Capture camera frame and inspect center ROI
            ret, frame = cap.read()
            if not ret:
                time.sleep(0.02)
                continue

            h, w, _ = frame.shape
            x1, y1, x2, y2 = int(w * 0.25), int(h * 0.25), int(w * 0.75), int(h * 0.75)
            roi = frame[y1:y2, x1:x2]

            blurred = cv2.GaussianBlur(roi, (7, 7), 0)
            hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

            red_mask = cv2.bitwise_or(
                cv2.inRange(hsv, RED_LOWER_1, RED_UPPER_1),
                cv2.inRange(hsv, RED_LOWER_2, RED_UPPER_2),
            )
            blue_mask = cv2.inRange(hsv, BLUE_LOWER, BLUE_UPPER)

            kernel = np.ones((5, 5), np.uint8)
            red_area = cv2.countNonZero(cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel))
            blue_area = cv2.countNonZero(cv2.morphologyEx(blue_mask, cv2.MORPH_OPEN, kernel))

            detected = None
            if red_area > MIN_BOX_AREA and red_area > blue_area:
                detected = "RED"
            elif blue_area > MIN_BOX_AREA and blue_area > red_area:
                detected = "BLUE"

            # 3. Trigger internally stored Mega path when Vision is armed & idle
            if vision_armed and not busy:
                if waiting_for_clear:
                    if detected is None:
                        waiting_for_clear = False
                        last_color = None
                        stable_count = 0
                elif detected is not None and detected == last_color:
                    stable_count += 1
                    if stable_count >= CONFIRM_FRAMES:
                        stable_count = 0
                        waiting_for_clear = True
                        busy = True
                        active_job = detected
                        print(f"[VISION] Triggering stored {detected} path on Mega...")
                        ser.write(f"P,{detected}\n".encode("ascii"))
                else:
                    last_color = detected
                    stable_count = 1 if detected else 0

            # 4. Draw live HUD & handle optional keyboard controls
            if has_display:
                box_bgr = (
                    (0, 0, 255) if detected == "RED"
                    else ((255, 120, 0) if detected == "BLUE" else (0, 220, 0))
                )
                cv2.rectangle(frame, (x1, y1), (x2, y2), box_bgr, 2)

                arm_text = "ARMED" if vision_armed else "STANDBY"
                arm_bgr = (0, 255, 0) if vision_armed else (0, 200, 255)
                cv2.putText(
                    frame,
                    f"Vision: {arm_text} | Detected: {detected or 'NONE'}",
                    (15, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    arm_bgr,
                    2,
                )
                cv2.putText(
                    frame,
                    f"SRAM Slots -> RED: {slot_frames['RED']}f | BLUE: {slot_frames['BLUE']}f",
                    (15, 55),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (230, 230, 230),
                    1,
                )
                cv2.putText(
                    frame,
                    status_msg,
                    (15, h - 18),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (255, 255, 255),
                    1,
                )

                cv2.imshow("Thumb-E Vision Sort (Internal SRAM Paths)", frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                elif key == ord("v"):
                    vision_armed = not vision_armed
                    waiting_for_clear = False
                    stable_count = 0
                    status_msg = (
                        "AUTO VISION ARMED (Laptop Override)"
                        if vision_armed
                        else "AUTO VISION OFF"
                    )
                elif key == ord("r") and not busy:
                    busy = True
                    active_job = "RED"
                    ser.write(b"P,RED\n")
                elif key == ord("b") and not busy:
                    busy = True
                    active_job = "BLUE"
                    ser.write(b"P,BLUE\n")
                elif key == ord("x"):
                    ser.write(b"X\n")
            else:
                time.sleep(0.02)

    finally:
        cap.release()
        if has_display:
            cv2.destroyAllWindows()
        ser.close()
        print("[CLOSED] Serial port and camera released.")


if __name__ == "__main__":
    main()