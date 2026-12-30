import os
import time
from datetime import datetime
import cv2
from picamera2 import Picamera2
from pymavlink import mavutil

# --- FLIGHT SETTINGS ---
SERIAL_PORT = '/dev/serial0'
BAUD_RATE = 921600
TARGET_ALT_METERS = 1.52   # 5 feet
HOVER_SECONDS = 5          # Time to hover at 5 feet
COUNTDOWN_SECONDS = 10     # Time to step back safely before arming
PHOTO_INTERVAL = 0.5       # Save 1 photo every 0.5 seconds

# Camera Module 3 (640x480 mode)
WIDTH, HEIGHT = 640, 480

# Create a dedicated folder for this hover flight's photos & text log
RUN_ID = datetime.now().strftime('%Y%m%d_%H%M%S')
PHOTO_DIR = f"hover_photos_{RUN_ID}"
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

def snap_photo(picam2, label):
    """Captures and saves a JPEG photo with altitude/status text stamped on it."""
    global photo_count, last_photo_time
    now = time.time()
    if (now - last_photo_time) < PHOTO_INTERVAL:
        return
    last_photo_time = now
    photo_count += 1

    frame = picam2.capture_array()
    img_bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    cv2.putText(img_bgr, label, (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2)

    filename = os.path.join(PHOTO_DIR, f"hover_{photo_count:03d}.jpg")
    cv2.imwrite(filename, img_bgr)
    log_event(f"Photo saved: {filename} ({label})")

log_event("=== FIRST HOVER TEST LOG STARTED ===")
log_event(f"Target Altitude: {TARGET_ALT_METERS}m (5.0 ft) | Hover Time: {HOVER_SECONDS}s")

# 1. Connect to Pixhawk
log_event("Connecting to Pixhawk...")
m = mavutil.mavlink_connection(SERIAL_PORT, baud=BAUD_RATE, source_system=1, source_component=191)
m.wait_heartbeat()
log_event(f"Connected to Pixhawk (System {m.target_system}, Component {m.target_component})")

# Log initial GPS status
gps = m.recv_match(type='GPS_RAW_INT', blocking=True, timeout=3)
if gps:
    log_event(f"Initial GPS Fix Type: {gps.fix_type} | Satellites Visible: {gps.satellites_visible}")

# 2. Start Camera Module 3 with fixed outdoor ground focus
log_event("Starting Camera Module 3...")
picam2 = Picamera2()
config = picam2.create_preview_configuration(main={"size": (WIDTH, HEIGHT), "format": "RGB888"})
picam2.configure(config)
picam2.start()
picam2.set_controls({"AfMode": 0, "LensPosition": 0.5})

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

    # 5. Climb to 5 feet (1.52m) while snapping climb photos
    log_event(f"Commanding TAKEOFF to {TARGET_ALT_METERS}m (5.0 ft)...")
    m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0, 0, 0, 0, 0, 0, 0, TARGET_ALT_METERS
    )

    current_alt = 0.0
    while True:
        check_pixhawk_status(m)
        msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
        current_alt = msg.relative_alt / 1000.0
        alt_ft = current_alt * 3.28084
        log_event(f"CLIMB | Altitude: {current_alt:.2f} m ({alt_ft:.1f} ft)")
        snap_photo(picam2, f"CLIMB | Alt: {current_alt:.2f}m ({alt_ft:.1f}ft)")

        if current_alt >= TARGET_ALT_METERS * 0.90:
            log_event("STATUS: Reached 5 feet! Holding hover...")
            break
        time.sleep(0.1)

    # 6. Hover at 5 feet for 5 seconds while snapping photos
    hover_start = time.time()
    while (time.time() - hover_start) < HOVER_SECONDS:
        check_pixhawk_status(m)
        msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
        if msg:
            current_alt = msg.relative_alt / 1000.0
        alt_ft = current_alt * 3.28084
        log_event(f"HOVER | Altitude: {current_alt:.2f} m ({alt_ft:.1f} ft)")
        snap_photo(picam2, f"HOVER 5FT | Alt: {current_alt:.2f}m ({alt_ft:.1f}ft)")
        time.sleep(0.2)

    # 7. Land back down on GPS/barometer (mode 9 = LAND)
    log_event("Switching flight mode to LAND (9)...")
    m.mav.set_mode_send(m.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 9)

    while True:
        check_pixhawk_status(m)
        hb = m.recv_match(type='HEARTBEAT', blocking=False)
        if hb and not (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            log_event("STATUS: Touchdown confirmed — Motors DISARMED!")
            break

        msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
        if msg:
            current_alt = msg.relative_alt / 1000.0
            alt_ft = current_alt * 3.28084
            log_event(f"LANDING | Altitude: {current_alt:.2f} m ({alt_ft:.1f} ft)")
            snap_photo(picam2, f"LANDING | Alt: {current_alt:.2f}m ({alt_ft:.1f}ft)")
        time.sleep(0.2)

except Exception as e:
    log_event(f"ERROR: {e}")

finally:
    check_pixhawk_status(m)
    picam2.stop()
    log_event(f"=== HOVER TEST COMPLETE | Saved {photo_count} photos & log to '{PHOTO_DIR}/' ===")
    log_file.close()
