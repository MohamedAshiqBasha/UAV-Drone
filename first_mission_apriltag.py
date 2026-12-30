import os
import time
import math
from datetime import datetime
import cv2
import numpy as np
from picamera2 import Picamera2
from pymavlink import mavutil

# --- MISSION SETTINGS ---
SERIAL_PORT = '/dev/serial0'
BAUD_RATE = 921600
TARGET_ALT_METERS = 1.52   # 5 feet
TAG_ID = 0
SEARCH_TIMEOUT = 5.0       # Max seconds to search for AprilTag at 5 ft
COUNTDOWN_SECONDS = 10     # Time to step back before arming
PHOTO_INTERVAL = 0.5       # Save at most 1 photo every 0.5 seconds

# Camera Module 3 (640x480 mode) FOV
WIDTH, HEIGHT = 640, 480
HFOV = math.radians(66.0)
VFOV = math.radians(41.0)

# Create a dedicated folder for this flight's photos & text log
RUN_ID = datetime.now().strftime('%Y%m%d_%H%M%S')
PHOTO_DIR = f"flight_photos_{RUN_ID}"
os.makedirs(PHOTO_DIR, exist_ok=True)
LOG_PATH = os.path.join(PHOTO_DIR, "flight_log.txt")
log_file = open(LOG_PATH, "w", buffering=1)

photo_count = 0
last_photo_time = 0.0

def log_event(text):
    """Prints to terminal AND writes timestamped entry to flight_log.txt."""
    stamp = datetime.now().strftime('%H:%M:%S.%f')[:-3]
    line = f"[{stamp}] {text}"
    print(line)
    log_file.write(line + "\n")

def check_pixhawk_status(m):
    """Captures Mission Planner-style STATUSTEXT messages from Pixhawk."""
    while True:
        st = m.recv_match(type='STATUSTEXT', blocking=False)
        if not st:
            break
        msg_text = st.text.decode('utf-8', errors='ignore') if isinstance(st.text, bytes) else str(st.text)
        log_event(f"[PIXHAWK MSG] {msg_text}")

def save_annotated_photo(frame_rgb, label, corners=None):
    """Saves a JPEG photo with optional green AprilTag outline and text."""
    global photo_count, last_photo_time
    now = time.time()
    if (now - last_photo_time) < PHOTO_INTERVAL:
        return
    last_photo_time = now
    photo_count += 1

    img_bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
    if corners is not None:
        pts = corners.astype(int).reshape((-1, 1, 2))
        cv2.polylines(img_bgr, [pts], True, (0, 255, 0), 3)

    cv2.putText(img_bgr, label, (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    filename = os.path.join(PHOTO_DIR, f"img_{photo_count:03d}.jpg")
    cv2.imwrite(filename, img_bgr)
    log_event(f"Photo saved: {filename} ({label})")

def process_frame(picam2, aruco_dict, aruco_params, m, save_if_found=True):
    """Captures one frame, checks for AprilTag, sends LANDING_TARGET, and saves photo."""
    frame = picam2.capture_array()
    gray = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
    corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)

    if ids is not None:
        for i, marker_id in enumerate(ids.flatten()):
            if int(marker_id) == TAG_ID:
                pts = corners[i][0]
                cx = float(np.mean(pts[:, 0]))
                cy = float(np.mean(pts[:, 1]))

                angle_x = ((cx - (WIDTH / 2.0)) / (WIDTH / 2.0)) * (HFOV / 2.0)
                angle_y = ((cy - (HEIGHT / 2.0)) / (HEIGHT / 2.0)) * (VFOV / 2.0)

                m.mav.landing_target_send(
                    int(time.time() * 1e6),
                    0,
                    mavutil.mavlink.MAV_FRAME_BODY_FRD,
                    angle_x,
                    angle_y,
                    0.0,
                    0.0,
                    0.0
                )
                deg_x, deg_y = math.degrees(angle_x), math.degrees(angle_y)
                if save_if_found:
                    save_annotated_photo(frame, f"TAG {TAG_ID} | X:{deg_x:.1f} Y:{deg_y:.1f}", pts)
                return True, deg_x, deg_y, frame
    return False, 0.0, 0.0, frame

log_event("=== APRILTAG PRECISION LANDING MISSION LOG STARTED ===")
log_event(f"Target Altitude: {TARGET_ALT_METERS}m (5.0 ft) | Tag ID: {TAG_ID} | Search Timeout: {SEARCH_TIMEOUT}s")

# 1. Connect to Pixhawk
log_event("Connecting to Pixhawk...")
m = mavutil.mavlink_connection(SERIAL_PORT, baud=BAUD_RATE, source_system=1, source_component=191)
m.wait_heartbeat()
log_event(f"Connected to Pixhawk (System {m.target_system}, Component {m.target_component})")

gps = m.recv_match(type='GPS_RAW_INT', blocking=True, timeout=3)
if gps:
    log_event(f"Initial GPS Fix Type: {gps.fix_type} | Satellites Visible: {gps.satellites_visible}")

# 2. Start Camera Module 3 with fixed outdoor focus
log_event("Starting Camera Module 3...")
picam2 = Picamera2()
config = picam2.create_preview_configuration(main={"size": (WIDTH, HEIGHT), "format": "RGB888"})
picam2.configure(config)
picam2.start()
picam2.set_controls({"AfMode": 0, "LensPosition": 0.5})

aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
aruco_params = cv2.aruco.DetectorParameters_create()

try:
    # 3. Safety Countdown
    for sec in range(COUNTDOWN_SECONDS, 0, -1):
        check_pixhawk_status(m)
        log_event(f"Arming in {sec} seconds... Stand clear!")
        time.sleep(1)

    # 4. Switch to GUIDED mode (4) and Arm
    log_event("Switching flight mode to GUIDED (4)...")
    m.mav.set_mode_send(m.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4)
    time.sleep(1)
    check_pixhawk_status(m)

    log_event("Sending ARM command...")
    m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 1, 0, 0, 0, 0, 0, 0
    )
    m.motors_armed_wait()
    log_event("STATUS: Motors ARMED!")
    time.sleep(1)

    # 5. Climb to 5 feet (1.52m)
    log_event(f"Commanding TAKEOFF to {TARGET_ALT_METERS}m (5.0 ft)...")
    m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0, 0, 0, 0, 0, 0, 0, TARGET_ALT_METERS
    )

    while True:
        check_pixhawk_status(m)
        msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
        alt = msg.relative_alt / 1000.0
        log_event(f"CLIMB | Altitude: {alt:.2f} m ({alt * 3.28084:.1f} ft)")
        if alt >= TARGET_ALT_METERS * 0.90:
            log_event("STATUS: Reached 5 feet!")
            break
        time.sleep(0.1)

    # 6. Search Pause (up to 5 seconds) for AprilTag lock before descending
    log_event(f"Searching for AprilTag ID {TAG_ID} (up to {SEARCH_TIMEOUT}s)...")
    search_start = time.time()
    tag_found = False
    last_frame = None

    while (time.time() - search_start) < SEARCH_TIMEOUT:
        check_pixhawk_status(m)
        found, ax, ay, last_frame = process_frame(picam2, aruco_dict, aruco_params, m)
        if found:
            log_event(f"STATUS: AprilTag LOCKED! (X: {ax:.1f} deg, Y: {ay:.1f} deg)")
            tag_found = True
            break
        time.sleep(0.03)

    if not tag_found:
        log_event("WARNING: Tag not seen within 5s — saving diagnostic photo & falling back to GPS landing!")
        if last_frame is not None:
            save_annotated_photo(last_frame, "5FT SEARCH - NO TAG SEEN")

    # 7. Switch to LAND mode (9) and keep streaming + snapping photos until touchdown
    log_event("Switching flight mode to LAND (9)...")
    m.mav.set_mode_send(m.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 9)

    last_log_time = 0.0
    while True:
        check_pixhawk_status(m)
        hb = m.recv_match(type='HEARTBEAT', blocking=False)
        if hb and not (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            log_event("STATUS: Touchdown confirmed — Motors DISARMED!")
            break

        found, ax, ay, _ = process_frame(picam2, aruco_dict, aruco_params, m)
        msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
        alt_str = f" | Alt: {msg.relative_alt / 1000.0:.2f}m" if msg else ""

        if found:
            log_event(f"GUIDING TO TAG | X: {ax:.1f} deg | Y: {ay:.1f} deg{alt_str}")
        elif (time.time() - last_log_time) >= 0.5 and msg:
            last_log_time = time.time()
            log_event(f"DESCENT (No Tag in Frame){alt_str}")

        time.sleep(0.03)

except Exception as e:
    log_event(f"ERROR: {e}")

finally:
    check_pixhawk_status(m)
    picam2.stop()
    log_event(f"=== MISSION COMPLETE | Saved {photo_count} photos & log to '{PHOTO_DIR}/' ===")
    log_file.close()
