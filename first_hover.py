import os
import time
import argparse
from datetime import datetime
import cv2
from picamera2 import Picamera2
from pymavlink import mavutil

# ==============================================================================
# 1. COMMAND-LINE ARGUMENT PARSING (PASS TARGET HEIGHT WHEN RUNNING SCRIPT)
# ==============================================================================
parser = argparse.ArgumentParser(description="Autonomous Drone Hover & Photo Capture Test")
group = parser.add_mutually_exclusive_group()
group.add_argument("--feet", type=float, default=5.0, help="Target hover height in feet (default: 5.0)")
group.add_argument("--meters", type=float, help="Target hover height in meters (overrides --feet)")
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
HOVER_SECONDS = 5.0            # How long to hold steady at target altitude
COUNTDOWN_SECONDS = 10         # Pre-arm safety countdown so pilot can step back
PHOTO_INTERVAL = 1.0           # Snap 1 photo every 1.0 second during climb/hover/land
WIDTH, HEIGHT = 640, 480       # Camera Module 3 resolution (fast & sharp)

BASE_DIR = os.path.expanduser("~/UAV-Drone")
RUN_ID = datetime.now().strftime('%Y%m%d_%H%M%S')
PHOTO_DIR = os.path.join(BASE_DIR, f"hover_photos_{RUN_ID}")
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
        stage (str): Current mission phase (e.g., 'INIT', 'PRE-TAKEOFF', 'CLIMB', 'HOVER', 'LAND').
        message (str): Detailed description of the event or telemetry reading.
    """
    stamp = datetime.now().strftime('%H:%M:%S.%f')[:-3]
    formatted_line = f"[{stamp}] [{stage:<12}] {message}"
    print(formatted_line)
    log_file.write(formatted_line + "\n")


def check_pixhawk_status(m):
    """
    Reads all pending STATUSTEXT and COMMAND_ACK messages from the Pixhawk.
    Captures the exact status/warning messages shown in Mission Planner's Messages tab
    (PreArm checks, EKF status, GPS fix changes, and command confirmations).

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


def snap_photo(picam2, stage, overlay_text, force=False):
    """
    Captures an RGB frame from Camera Module 3, converts it to BGR for OpenCV,
    stamps a readable status banner across the top, and saves it as a numbered JPEG.

    Parameters:
        picam2 (Picamera2): Initialized Picamera2 camera object.
        stage (str): Mission stage name for filename and logging.
        overlay_text (str): Text drawn onto the top banner of the saved photo.
        force (bool): If True, ignores PHOTO_INTERVAL and captures immediately
                      (used for mandatory Before-Takeoff and After-Landing shots).
    """
    global photo_count, last_photo_time
    now = time.time()

    if not force and (now - last_photo_time) < PHOTO_INTERVAL:
        return

    last_photo_time = now
    photo_count += 1

    frame_rgb = picam2.capture_array()
    img_bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)

    cv2.rectangle(img_bgr, (0, 0), (WIDTH, 45), (0, 0, 0), -1)
    cv2.putText(img_bgr, overlay_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)

    filename = os.path.join(PHOTO_DIR, f"hover_{photo_count:03d}_{stage.lower()}.jpg")
    cv2.imwrite(filename, img_bgr)
    log_event("CAMERA", f"Saved photo #{photo_count:03d}: {os.path.basename(filename)} | Label: '{overlay_text}'")


# ==============================================================================
# 4. MAIN AUTONOMOUS FLIGHT SEQUENCE
# ==============================================================================
log_event("BOOT", "=== FIRST HOVER MISSION STARTED ===")
log_event("CONFIG", f"Target Height: {TARGET_ALT_FEET:.2f} ft ({TARGET_ALT_METERS:.2f} m) | Hover Duration: {HOVER_SECONDS}s")
log_event("CONFIG", f"Output Directory: {PHOTO_DIR}")

# Step 1: Connect to Pixhawk over wired TELEM2 UART
log_event("MAVLINK", f"Opening serial connection on {SERIAL_PORT} at {BAUD_RATE} baud...")
m = mavutil.mavlink_connection(SERIAL_PORT, baud=BAUD_RATE, source_system=1, source_component=191)
m.wait_heartbeat()
log_event("MAVLINK", f"Heartbeat received! Connected to Pixhawk (System {m.target_system}, Component {m.target_component})")

# Explicitly request 10 Hz telemetry stream over TELEM2
log_event("MAVLINK", "Requesting 10 Hz ALL telemetry data stream from Pixhawk...")
m.mav.request_data_stream_send(
    m.target_system, m.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
)
time.sleep(1.0)
check_pixhawk_status(m)

# Step 2: Initialize Raspberry Pi Camera Module 3
log_event("CAMERA", "Initializing Camera Module 3 (640x480, fixed outdoor ground focus LensPosition=0.5)...")
picam2 = Picamera2()
config = picam2.create_preview_configuration(main={"size": (WIDTH, HEIGHT), "format": "RGB888"})
picam2.configure(config)
picam2.start()
picam2.set_controls({"AfMode": 0, "LensPosition": 0.5})
time.sleep(1.0)

try:
    # Step 3: Mandatory BEFORE-TAKEOFF baseline photo & telemetry check
    alt_m, alt_ft, sats, fix = get_telemetry_snapshot(m)
    log_event("PRE-TAKEOFF", f"Ground Telemetry -> Alt: {alt_m:.2f}m | GPS Fix: {fix} | Satellites: {sats}")
    snap_photo(picam2, "PRE_TAKEOFF", f"BEFORE TAKEOFF | Target: {TARGET_ALT_FEET:.1f}ft | Sats: {sats}", force=True)

    # Step 4: Safety Countdown before arming motors
    for sec in range(COUNTDOWN_SECONDS, 0, -1):
        check_pixhawk_status(m)
        log_event("COUNTDOWN", f"Arming motors in {sec} seconds... Keep clear of propellers!")
        time.sleep(1.0)

    # Step 5: Switch to GUIDED mode (ArduCopter Mode 4)
    log_event("MODE", "Commanding flight mode change to GUIDED (Mode 4)...")
    m.mav.set_mode_send(m.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4)
    time.sleep(1.0)
    check_pixhawk_status(m)

    # Step 6: Arm Motors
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

    # Step 7: Takeoff to user-specified height (captures 1 photo every second during climb)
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
        snap_photo(picam2, "CLIMB", f"CLIMBING | Alt: {alt_ft:.1f}ft ({current_alt:.2f}m)")

        if current_alt >= TARGET_ALT_METERS * 0.90:
            log_event("CLIMB", f"TARGET REACHED: Drone reached {alt_ft:.1f} ft ({current_alt:.2f} m)!")
            break

    # Step 8: Hold steady hover at target altitude while snapping photos every 1.0s
    log_event("HOVER", f"Holding steady hover at {TARGET_ALT_FEET:.1f} ft for {HOVER_SECONDS} seconds...")
    hover_start = time.time()
    while (time.time() - hover_start) < HOVER_SECONDS:
        check_pixhawk_status(m)
        msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
        if msg:
            current_alt = msg.relative_alt / 1000.0
			alt_ft = current_alt * 3.28084
			remaining = max(0.0, HOVER_SECONDS - (time.time() - hover_start))
			log_event("HOVER", f"Hovering -> Alt: {current_alt:.2f} m ({alt_ft:.1f} ft) | Time left: {remaining:.1f}s")
			snap_photo(picam2, "HOVER", f"HOVERING | Alt: {alt_ft:.1f}ft ({current_alt:.2f}m)")
			time.sleep(0.2)

# Step 9: Switch to LAND mode (ArduCopter Mode 9) and snap photos every 1.0s during descent
	log_event("LAND", "Commanding flight mode change to LAND (Mode 9)...")
	m.mav.set_mode_send(m.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 9)
	time.sleep(0.5)
	check_pixhawk_status(m)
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
			log_event("DESCENT", f"Descending -> Current Alt: {current_alt:.2f} m ({alt_ft:.1f} ft)")
snap_photo(picam2, "DESCENT", f"LANDING | Alt: {alt_ft:.1f}ft ({current_alt:.2f}m)")
time.sleep(0.2)
# Step 10: Mandatory AFTER-LANDING photo once propellers have completely stopped
time.sleep(1.5)
alt_m, alt_ft, sats, fix = get_telemetry_snapshot(m)
log_event("POST-LAND", f"Ground Telemetry -> Final Alt: {alt_m:.2f}m | Sats: {sats}")
snap_photo(picam2, "AFTER_LANDING", f"AFTER LANDING | Disarmed | Final Alt: {alt_ft:.1f}ft", force=True)
except KeyboardInterrupt:
log_event("ABORT", "Mission interrupted manually by user (Ctrl+C)!")
except Exception as e:
log_event("ERROR", f"Unexpected exception occurred: {e}")
finally:
check_pixhawk_status(m)
picam2.stop()
log_event("SHUTDOWN", f"Camera stopped. Saved {photo_count} total photos & detailed log in '{PHOTO_DIR}/'")
log_event("SHUTDOWN", "=== FIRST HOVER MISSION FINISHED ===")
log_file.close()
EOF
