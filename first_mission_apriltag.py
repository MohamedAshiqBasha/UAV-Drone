import os
import time
import math
import argparse
from datetime import datetime
import cv2
import numpy as np
from picamera2 import Picamera2
from pymavlink import mavutil

# ==============================================================================
# 1. COMMAND-LINE ARGUMENT PARSING (PASS TARGET HEIGHT WHEN RUNNING SCRIPT)
# ==============================================================================
parser = argparse.ArgumentParser(description="Autonomous Drone AprilTag Precision Landing Mission")
group = parser.add_mutually_exclusive_group()
group.add_argument("--feet", type=float, default=5.0, help="Target takeoff height in feet (default: 5.0)")
group.add_argument("--meters", type=float, help="Target takeoff height in meters (overrides --feet)")
args = parser.parse_args()

if args.meters is not None:
    TARGET_ALT_METERS = args.meters
    TARGET_ALT_FEET = args.meters * 3.28084
else:
    TARGET_ALT_FEET = args.feet
    TARGET_ALT_METERS = args.feet * 0.3048

# ==============================================================================
# 2. HARDWARE & MISSION CONFIGURATION CONSTANTS
# ==============================================================================
SERIAL_PORT = '/dev/serial0'   # Wired UART connection to Pixhawk TELEM2
BAUD_RATE = 921600             # Must match SERIAL2_BAUD = 921 in Mission Planner
TAG_ID = 0                     # Target AprilTag ID (tag36h11 Page 1 = ID 0)
SEARCH_TIMEOUT = 5.0           # Seconds to search for AprilTag at target altitude before fallback
COUNTDOWN_SECONDS = 10         # Pre-arm safety countdown so pilot can step back
PHOTO_INTERVAL = 1.0           # Snap 1 photo every 1.0 second during climb/search/descent

# Camera Module 3 (640x480 mode) Field of View
WIDTH, HEIGHT = 640, 480
HFOV = math.radians(66.0)
VFOV = math.radians(41.0)

BASE_DIR = os.path.expanduser("~/UAV-Drone")
RUN_ID = datetime.now().strftime('%Y%m%d_%H%M%S')
PHOTO_DIR = os.path.join(BASE_DIR, f"flight_photos_{RUN_ID}")
os.makedirs(PHOTO_DIR, exist_ok=True)

LOG_PATH = os.path.join(PHOTO_DIR, "flight_log.txt")
log_file = open(LOG_PATH, "w", buffering=1)

photo_count = 0
last_photo_time = 0.0


# ==============================================================================
# 3. HELPER METHODS (WITH FULL DESCRIPTIONS)
# ==============================================================================
def log_event(stage, message):
    """
    Prints a timestamped process message to the terminal AND writes it to flight_log.txt.

    Parameters:
        stage (str): Current mission phase (e.g., 'INIT', 'PRE-TAKEOFF', 'CLIMB', 'TAG-SEARCH', 'GUIDING').
        message (str): Detailed description of the event or telemetry reading.
    """
    stamp = datetime.now().strftime('%H:%M:%S.%f')[:-3]
    formatted_line = f"[{stamp}] [{stage:<12}] {message}"
    print(formatted_line)
    log_file.write(formatted_line + "\n")


def check_pixhawk_status(m):
    """
    Reads all pending STATUSTEXT and COMMAND_ACK messages from the Pixhawk.
    Logs PreArm alerts, EKF/GPS updates, and command acceptances into flight_log.txt.

    Parameters:
        m (mavfile): Active pymavlink connection object.
    """
    while True:
        st = m.recv_match(type='STATUSTEXT', blocking=False)
        if not st:
            break
        msg_text = st.text.decode('utf-8', errors='ignore') if isinstance(st.text, bytes) else str(st.text)
        log_event("PIXHAWK-MSG", msg_text.strip())

    while True:
        ack = m.recv_match(type='COMMAND_ACK', blocking=False)
        if not ack:
            break
        log_event("PIXHAWK-ACK", f"Command ID {ack.command} -> Result Code {ack.result} (0=Accepted)")


def get_telemetry_snapshot(m):
    """
    Reads the latest relative altitude (meters & feet) and GPS satellite count without blocking.

    Parameters:
        m (mavfile): Active pymavlink connection object.

    Returns:
        tuple: (alt_meters, alt_feet, sats_visible, fix_type)
    """
    alt_m = 0.0
    sats = -1
    fix = -1

    pos = m.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
    if pos:
        alt_m = pos.relative_alt / 1000.0

    gps = m.recv_match(type='GPS_RAW_INT', blocking=False)
    if gps:
        sats = gps.satellites_visible
        fix = gps.fix_type

    return alt_m, alt_m * 3.28084, sats, fix


def save_annotated_photo(frame_rgb, stage, overlay_text, corners=None, force=False):
    """
    Saves a JPEG photo from Camera Module 3 with a readable top status banner and,
    if an AprilTag was detected, draws a bright green polygon around the tag's 4 corners.

    Parameters:
        frame_rgb (ndarray): Raw RGB image captured by Picamera2.
        stage (str): Current mission stage name for the filename and log.
        overlay_text (str): Status/altitude/angle text printed across the top of the image.
        corners (ndarray | None): Optional 4x2 array of detected AprilTag corner pixels.
        force (bool): If True, bypasses PHOTO_INTERVAL and saves immediately.
    """
    global photo_count, last_photo_time
    now = time.time()

    if not force and (now - last_photo_time) < PHOTO_INTERVAL:
        return

    last_photo_time = now
    photo_count += 1

    img_bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)

    if corners is not None:
        pts = corners.astype(int).reshape((-1, 1, 2))
        cv2.polylines(img_bgr, [pts], True, (0, 255, 0), 3)

    cv2.rectangle(img_bgr, (0, 0), (WIDTH, 45), (0, 0, 0), -1)
    cv2.putText(img_bgr, overlay_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 0), 2)

    filename = os.path.join(PHOTO_DIR, f"mission_{photo_count:03d}_{stage.lower()}.jpg")
    cv2.imwrite(filename, img_bgr)
    log_event("CAMERA", f"Saved photo #{photo_count:03d}: {os.path.basename(filename)} | Label: '{overlay_text}'")


def detect_and_send_apriltag(picam2, aruco_dict, aruco_params, m, stage, alt_ft=0.0, send_mavlink=True):
    """
    Captures one camera frame, searches for AprilTag (tag36h11) ID 0, calculates horizontal
    and forward/back angular offsets in radians, optionally transmits LANDING_TARGET to
    the Pixhawk, and saves an annotated photo once per second.

    Parameters:
        picam2 (Picamera2): Active camera object.
        aruco_dict: OpenCV DICT_APRILTAG_36h11 dictionary.
        aruco_params: OpenCV DetectorParameters object.
        m (mavfile): Active pymavlink connection object.
        stage (str): Current flight stage label (e.g., 'CLIMB', 'TAG_SEARCH', 'DESCENT').
        alt_ft (float): Current altitude in feet for photo stamping.
        send_mavlink (bool): Whether to transmit LANDING_TARGET packets to ArduCopter.

    Returns:
        tuple: (tag_detected_bool, angle_x_deg, angle_y_deg, frame_rgb)
    """
    frame_rgb = picam2.capture_array()
    gray = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2GRAY)
    corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)

    if ids is not None:
        for i, marker_id in enumerate(ids.flatten()):
            if int(marker_id) == TAG_ID:
                pts = corners[i]
                cx = float(np.mean(pts[:, 0]))
                cy = float(np.mean(pts[:, 1]))

                angle_x = ((cx - (WIDTH / 2.0)) / (WIDTH / 2.0)) * (HFOV / 2.0)
                angle_y = ((cy - (HEIGHT / 2.0)) / (HEIGHT / 2.0)) * (VFOV / 2.0)

                if send_mavlink:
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
                save_annotated_photo(
                    frame_rgb,
                    stage,
                    f"{stage} | TAG LOCKED X:{deg_x:.1f} Y:{deg_y:.1f} | Alt:{alt_ft:.1f}ft",
                    corners=pts
                )
                return True, deg_x, deg_y, frame_rgb

    save_annotated_photo(frame_rgb, stage, f"{stage} | Searching Tag | Alt:{alt_ft:.1f}ft")
    return False, 0.0, 0.0, frame_rgb


# ==============================================================================
# 4. MAIN AUTONOMOUS APRILTAG MISSION SEQUENCE
# ==============================================================================
log_event("BOOT", "=== APRILTAG PRECISION LANDING MISSION STARTED ===")
log_event("CONFIG", f"Target Height: {TARGET_ALT_FEET:.2f} ft ({TARGET_ALT_METERS:.2f} m) | Target Tag ID: {TAG_ID}")
log_event("CONFIG", f"Search Timeout: {SEARCH_TIMEOUT}s | Output Directory: {PHOTO_DIR}")

# Step 1: Connect to Pixhawk & request 10 Hz telemetry stream
log_event("MAVLINK", f"Opening serial connection on {SERIAL_PORT} at {BAUD_RATE} baud...")
m = mavutil.mavlink_connection(SERIAL_PORT, baud=BAUD_RATE, source_system=1, source_component=191)
m.wait_heartbeat()
log_event("MAVLINK", f"Heartbeat received! Connected to Pixhawk (System {m.target_system}, Component {m.target_component})")

log_event("MAVLINK", "Requesting 10 Hz ALL telemetry data stream from Pixhawk...")
m.mav.request_data_stream_send(
    m.target_system, m.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
)
time.sleep(1.0)
check_pixhawk_status(m)

# Step 2: Initialize Camera Module 3 & OpenCV 4.6 AprilTag Detector
log_event("CAMERA", "Initializing Camera Module 3 (640x480, fixed outdoor ground focus LensPosition=0.5)...")
picam2 = Picamera2()
config = picam2.create_preview_configuration(main={"size": (WIDTH, HEIGHT), "format": "RGB888"})
picam2.configure(config)
picam2.start()
picam2.set_controls({"AfMode": 0, "LensPosition": 0.5})
time.sleep(1.0)
aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
aruco_params = cv2.aruco.DetectorParameters_create()
try:
# Step 3: Mandatory BEFORE-TAKEOFF photo & tag visibility check
alt_m, alt_ft, sats, fix = get_telemetry_snapshot(m)
log_event("PRE-TAKEOFF", f"Ground Telemetry -> Alt: {alt_m:.2f}m | GPS Fix: {fix} | Satellites: {sats}")
found_ground, gx, gy, ground_frame = detect_and_send_apriltag(
picam2, aruco_dict, aruco_params, m, "PRE_TAKEOFF", alt_ft=0.0, send_mavlink=False
)
save_annotated_photo(
ground_frame, "PRE_TAKEOFF",
f"BEFORE TAKEOFF | Tag Visible: {found_ground} | Sats: {sats}", force=True
)
# Step 4: Safety Countdown before arming motors
for sec in range(COUNTDOWN_SECONDS, 0, -1):
check_pixhawk_status(m)
log_event("COUNTDOWN", f"Arming motors in {sec} seconds... Keep clear of propellers!")
time.sleep(1.0)
# Step 5: Switch to GUIDED mode (ArduCopter Mode 4) & Arm
log_event("MODE", "Commanding flight mode change to GUIDED (Mode 4)...")
m.mav.set_mode_send(m.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4)
time.sleep(1.0)
check_pixhawk_status(m)
log_event("ARMING", "Sending ARM command (MAV_CMD_COMPONENT_ARM_DISARM = 1)...")
m.mav.command_long_send(
m.target_system, m.target_component,
mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
0, 1, 0, 0, 0, 0, 0, 0
)
m.motors_armed_wait()
check_pixhawk_status(m)
log_event("ARMING", "CONFIRMED: Motors are ARMED!")
time.sleep(1.0)
# Step 6: Climb to user-specified height (captures 1 photo every second during takeoff)
log_event("TAKEOFF", f"Sending NAV_TAKEOFF command to {TARGET_ALT_FEET:.2f} ft ({TARGET_ALT_METERS:.2f} m)...")
m.mav.command_long_send(
m.target_system, m.target_component,
mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
0, 0, 0, 0, 0, 0, 0, TARGET_ALT_METERS
)
current_alt = 0.0
climb_start = time.time()
max_climb_time = max(10.0, TARGET_ALT_METERS * 4.0)
while (time.time() - climb_start) < max_climb_time:
check_pixhawk_status(m)
msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=0.5)
if msg:
current_alt = msg.relative_alt / 1000.0
alt_ft = current_alt * 3.28084
log_event("CLIMB", f"Ascending -> Current Alt: {current_alt:.2f} m ({alt_ft:.1f} ft) / Target: {TARGET_ALT_FEET:.1f} ft")
detect_and_send_apriltag(picam2, aruco_dict, aruco_params, m, "CLIMB", alt_ft=alt_ft, send_mavlink=True)
if current_alt >= TARGET_ALT_METERS * 0.90:
log_event("CLIMB", f"TARGET REACHED: Drone reached {alt_ft:.1f} ft ({current_alt:.2f} m)!")
break
# Step 7: Search Pause at target altitude (up to SEARCH_TIMEOUT seconds) to lock onto AprilTag
log_event("TAG-SEARCH", f"Scanning for AprilTag ID {TAG_ID} at {TARGET_ALT_FEET:.1f} ft (max {SEARCH_TIMEOUT}s)...")
search_start = time.time()
tag_found = False
while (time.time() - search_start) < SEARCH_TIMEOUT:
check_pixhawk_status(m)
msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
if msg:
current_alt = msg.relative_alt / 1000.0
alt_ft = current_alt * 3.28084
found, ax, ay, _ = detect_and_send_apriltag(
picam2, aruco_dict, aruco_params, m, "TAG_SEARCH", alt_ft=alt_ft, send_mavlink=True
)
if found:
log_event("TAG-SEARCH", f"TAG LOCKED! Offsets -> X: {ax:.1f} deg, Y: {ay:.1f} deg | Starting precision descent...")
tag_found = True
break
time.sleep(0.03)
if not tag_found:
log_event("TAG-SEARCH", f"WARNING: Tag ID {TAG_ID} not seen within {SEARCH_TIMEOUT}s — falling back to GPS landing!")
# Step 8: Switch to LAND mode (Mode 9) and continuously guide to AprilTag until touchdown
log_event("LAND", "Commanding flight mode change to LAND (Mode 9)...")
m.mav.set_mode_send(m.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 9)
time.sleep(0.5)
check_pixhawk_status(m)
last_descent_log = 0.0
while True:
check_pixhawk_status(m)
hb = m.recv_match(type='HEARTBEAT', blocking=False)
if hb and not (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
log_event("LAND", "TOUCHDOWN CONFIRMED: Motors automatically DISARMED on ground!")
break
msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
if msg:
current_alt = msg.relative_alt / 1000.0
alt_ft = current_alt * 3.28084
found, ax, ay, _ = detect_and_send_apriltag(
picam2, aruco_dict, aruco_params, m, "DESCENT", alt_ft=alt_ft, send_mavlink=True
)
if found:
log_event("GUIDING", f"Guiding to Tag -> X: {ax:.1f} deg | Y: {ay:.1f} deg | Alt: {alt_ft:.1f} ft ({current_alt:.2f} m)")
elif (time.time() - last_descent_log) >= 0.5:
last_descent_log = time.time()
log_event("DESCENT", f"Descending (Tag out of frame) -> Alt: {alt_ft:.1f} ft ({current_alt:.2f} m)")
time.sleep(0.03)
# Step 9: Mandatory AFTER-LANDING photo once propellers have stopped
time.sleep(1.5)
alt_m, alt_ft, sats, fix = get_telemetry_snapshot(m)
log_event("POST-LAND", f"Ground Telemetry -> Final Alt: {alt_m:.2f}m | Sats: {sats}")
final_frame = picam2.capture_array()
save_annotated_photo(
final_frame, "AFTER_LANDING",
f"AFTER LANDING | Disarmed | Final Alt: {alt_ft:.1f}ft", force=True
)
except KeyboardInterrupt:
log_event("ABORT", "Mission interrupted manually by user (Ctrl+C)!")
except Exception as e:
log_event("ERROR", f"Unexpected exception occurred: {e}")
finally:
check_pixhawk_status(m)
picam2.stop()
log_event("SHUTDOWN", f"Camera stopped. Saved {photo_count} total photos & detailed log in '{PHOTO_DIR}/'")
log_event("SHUTDOWN", "=== APRILTAG PRECISION LANDING MISSION FINISHED ===")
log_file.close()
EOF
