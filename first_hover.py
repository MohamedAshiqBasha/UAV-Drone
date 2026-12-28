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

# Create a dedicated folder for this hover flight's photos
PHOTO_DIR = f"hover_photos_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
os.makedirs(PHOTO_DIR, exist_ok=True)
photo_count = 0
last_photo_time = 0.0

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
    print(f"  [Photo saved: {filename}]")

# 1. Connect to Pixhawk
print("Connecting to Pixhawk...")
m = mavutil.mavlink_connection(SERIAL_PORT, baud=BAUD_RATE, source_system=1, source_component=191)
m.wait_heartbeat()
print("Connected to Pixhawk!")

# 2. Start Camera Module 3 with fixed outdoor ground focus
print("Starting Camera Module 3...")
picam2 = Picamera2()
config = picam2.create_preview_configuration(main={"size": (WIDTH, HEIGHT), "format": "RGB888"})
picam2.configure(config)
picam2.start()
picam2.set_controls({"AfMode": 0, "LensPosition": 0.5})

try:
    # 3. Safety Countdown
    for sec in range(COUNTDOWN_SECONDS, 0, -1):
        print(f"Arming in {sec} seconds... Stand clear!")
        time.sleep(1)

    # 4. Switch to GUIDED mode (4) and Arm
    m.mav.set_mode_send(m.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4)
    time.sleep(1)

    print("Arming motors...")
    m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 1, 0, 0, 0, 0, 0, 0
    )
    m.motors_armed_wait()
    print("Motors ARMED!")
    time.sleep(1)

    # 5. Climb to 5 feet (1.52m) while snapping climb photos
    print(f"Climbing to 5 feet ({TARGET_ALT_METERS}m)...")
    m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0, 0, 0, 0, 0, 0, 0, TARGET_ALT_METERS
    )

    current_alt = 0.0
    while True:
        msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
        current_alt = msg.relative_alt / 1000.0
        alt_ft = current_alt * 3.28084
        print(f"Altitude: {current_alt:.2f} m ({alt_ft:.1f} ft)")
        snap_photo(picam2, f"CLIMB | Alt: {current_alt:.2f}m ({alt_ft:.1f}ft)")

        if current_alt >= TARGET_ALT_METERS * 0.90:
            print("Reached 5 feet! Holding hover...")
            break
        time.sleep(0.1)

    # 6. Hover at 5 feet for 5 seconds while snapping photos
    hover_start = time.time()
    while (time.time() - hover_start) < HOVER_SECONDS:
        msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
        if msg:
            current_alt = msg.relative_alt / 1000.0
        alt_ft = current_alt * 3.28084
        snap_photo(picam2, f"HOVER 5FT | Alt: {current_alt:.2f}m ({alt_ft:.1f}ft)")
        time.sleep(0.1)

    # 7. Land back down on GPS/barometer (mode 9 = LAND)
    print("Landing back at starting position...")
    m.mav.set_mode_send(m.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 9)

    while True:
        hb = m.recv_match(type='HEARTBEAT', blocking=False)
        if hb and not (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            print("Touchdown confirmed — Motors DISARMED!")
            break

        msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
        if msg:
            current_alt = msg.relative_alt / 1000.0
        alt_ft = current_alt * 3.28084
        snap_photo(picam2, f"LANDING | Alt: {current_alt:.2f}m ({alt_ft:.1f}ft)")
        time.sleep(0.1)

finally:
    picam2.stop()
    print(f"Hover test complete! Saved {photo_count} photos inside '{PHOTO_DIR}/'.")
