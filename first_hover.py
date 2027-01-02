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

parser = argparse.ArgumentParser(
    description="Autonomous Drone Hover & Photo Capture Test"
)

group = parser.add_mutually_exclusive_group()

group.add_argument(
    "--feet",
    type=float,
    default=5.0,
    help="Target hover height in feet (default: 5.0)"
)

group.add_argument(
    "--meters",
    type=float,
    help="Target hover height in meters (overrides --feet)"
)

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

SERIAL_PORT = "/dev/serial0"    # Wired UART connection to Pixhawk TELEM2
BAUD_RATE = 921600              # Must match SERIAL2_BAUD = 921
HOVER_SECONDS = 5.0             # Time to hover at target altitude
COUNTDOWN_SECONDS = 10          # Pre-arm safety countdown
PHOTO_INTERVAL = 1.0            # Capture one photo every second
WIDTH, HEIGHT = 640, 480        # Camera Module 3 resolution

BASE_DIR = os.path.expanduser("~/UAV-Drone")

RUN_ID = datetime.now().strftime("%Y%m%d_%H%M%S")

PHOTO_DIR = os.path.join(
    BASE_DIR,
    f"hover_photos_{RUN_ID}"
)

os.makedirs(PHOTO_DIR, exist_ok=True)

LOG_PATH = os.path.join(PHOTO_DIR, "flight_log.txt")

log_file = open(LOG_PATH, "w", buffering=1)

photo_count = 0
last_photo_time = 0.0


# ==============================================================================
# 3. HELPER METHODS
# ==============================================================================

def log_event(stage, message):
    """
    Prints a timestamped message to the terminal
    and writes it to flight_log.txt.

    Parameters:
        stage (str): Current mission phase.
        message (str): Event description or telemetry reading.
    """

    stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]

    formatted_line = f"[{stamp}] [{stage:<12}] {message}"

    print(formatted_line)

    log_file.write(formatted_line + "\n")


def check_pixhawk_status(m):
    """
    Reads pending STATUSTEXT and COMMAND_ACK messages
    from the Pixhawk.

    Parameters:
        m (mavfile): Active pymavlink connection.
    """

    while True:
        st = m.recv_match(
            type="STATUSTEXT",
            blocking=False
        )

        if not st:
            break

        msg_text = (
            st.text.decode("utf-8", errors="ignore")
            if isinstance(st.text, bytes)
            else str(st.text)
        )

        log_event(
            "PIXHAWK-MSG",
            msg_text.strip()
        )

    while True:
        ack = m.recv_match(
            type="COMMAND_ACK",
            blocking=False
        )

        if not ack:
            break

        log_event(
            "PIXHAWK-ACK",
            f"Command ID {ack.command} -> "
            f"Result Code {ack.result} (0=Accepted)"
        )


def get_telemetry_snapshot(m):
    """
    Reads the latest relative altitude and GPS information.

    Parameters:
        m (mavfile): Active pymavlink connection.

    Returns:
        tuple: (alt_meters, alt_feet, sats_visible, fix_type)
    """

    alt_m = 0.0
    sats = -1
    fix = -1

    pos = m.recv_match(
        type="GLOBAL_POSITION_INT",
        blocking=False
    )

    if pos:
        alt_m = pos.relative_alt / 1000.0

    gps = m.recv_match(
        type="GPS_RAW_INT",
        blocking=False
    )

    if gps:
        sats = gps.satellites_visible
        fix = gps.fix_type

    return (
        alt_m,
        alt_m * 3.28084,
        sats,
        fix
    )


def snap_photo(picam2, stage, overlay_text, force=False):
    """
    Captures a photo using Camera Module 3.

    Converts RGB to BGR, adds a status banner,
    and saves the image as a numbered JPEG.

    Parameters:
        picam2 (Picamera2): Initialized camera object.
        stage (str): Current mission stage.
        overlay_text (str): Text displayed on photo.
        force (bool): Ignore photo interval when True.
    """

    global photo_count, last_photo_time

    now = time.time()

    if not force and (now - last_photo_time) < PHOTO_INTERVAL:
        return

    last_photo_time = now
    photo_count += 1

    frame_rgb = picam2.capture_array()

    img_bgr = cv2.cvtColor(
        frame_rgb,
        cv2.COLOR_RGB2BGR
    )

    cv2.rectangle(
        img_bgr,
        (0, 0),
        (WIDTH, 45),
        (0, 0, 0),
        -1
    )

    cv2.putText(
        img_bgr,
        overlay_text,
        (10, 30),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (0, 255, 0),
        2
    )

    filename = os.path.join(
        PHOTO_DIR,
        f"hover_{photo_count:03d}_{stage.lower()}.jpg"
    )

    cv2.imwrite(filename, img_bgr)

    log_event(
        "CAMERA",
        f"Saved photo #{photo_count:03d}: "
        f"{os.path.basename(filename)} | "
        f"Label: '{overlay_text}'"
    )


# ==============================================================================
# 4. MAIN AUTONOMOUS FLIGHT SEQUENCE
# ==============================================================================

log_event(
    "BOOT",
    "=== FIRST HOVER MISSION STARTED ==="
)

log_event(
    "CONFIG",
    f"Target Height: {TARGET_ALT_FEET:.2f} ft "
    f"({TARGET_ALT_METERS:.2f} m) | "
    f"Hover Duration: {HOVER_SECONDS}s"
)

log_event(
    "CONFIG",
    f"Output Directory: {PHOTO_DIR}"
)


# ------------------------------------------------------------------------------
# STEP 1: CONNECT TO PIXHAWK
# ------------------------------------------------------------------------------

log_event(
    "MAVLINK",
    f"Opening serial connection on {SERIAL_PORT} "
    f"at {BAUD_RATE} baud..."
)

m = mavutil.mavlink_connection(
    SERIAL_PORT,
    baud=BAUD_RATE,
    source_system=1,
    source_component=191
)

m.wait_heartbeat()

log_event(
    "MAVLINK",
    f"Heartbeat received! Connected to Pixhawk "
    f"(System {m.target_system}, "
    f"Component {m.target_component})"
)

log_event(
    "MAVLINK",
    "Requesting 10 Hz ALL telemetry data stream from Pixhawk..."
)

m.mav.request_data_stream_send(
    m.target_system,
    m.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL,
    10,
    1
)

time.sleep(1.0)

check_pixhawk_status(m)


# ------------------------------------------------------------------------------
# STEP 2: INITIALIZE RASPBERRY PI CAMERA MODULE 3
# ------------------------------------------------------------------------------

log_event(
    "CAMERA",
    "Initializing Camera Module 3 "
    "(640x480, fixed outdoor ground focus LensPosition=0.5)..."
)

picam2 = Picamera2()

config = picam2.create_preview_configuration(
    main={
        "size": (WIDTH, HEIGHT),
        "format": "RGB888"
    }
)

picam2.configure(config)
picam2.start()

picam2.set_controls({
    "AfMode": 0,
    "LensPosition": 0.5
})

time.sleep(1.0)


try:

    # --------------------------------------------------------------------------
    # STEP 3: BEFORE-TAKEOFF PHOTO AND TELEMETRY
    # --------------------------------------------------------------------------

    alt_m, alt_ft, sats, fix = get_telemetry_snapshot(m)

    log_event(
        "PRE-TAKEOFF",
        f"Ground Telemetry -> Alt: {alt_m:.2f}m | "
        f"GPS Fix: {fix} | Satellites: {sats}"
    )

    snap_photo(
        picam2,
        "PRE_TAKEOFF",
        f"BEFORE TAKEOFF | "
        f"Target: {TARGET_ALT_FEET:.1f}ft | "
        f"Sats: {sats}",
        force=True
    )

    # --------------------------------------------------------------------------
    # STEP 4: SAFETY COUNTDOWN
    # --------------------------------------------------------------------------

    for sec in range(COUNTDOWN_SECONDS, 0, -1):

        check_pixhawk_status(m)

        log_event(
            "COUNTDOWN",
            f"Arming motors in {sec} seconds... "
            "Keep clear of propellers!"
        )

        time.sleep(1.0)

    # --------------------------------------------------------------------------
    # STEP 5: SWITCH TO GUIDED MODE
    # --------------------------------------------------------------------------

    log_event(
        "MODE",
        "Commanding flight mode change to GUIDED (Mode 4)..."
    )

    m.mav.set_mode_send(
        m.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        4
    )

    time.sleep(1.0)

    check_pixhawk_status(m)

    # --------------------------------------------------------------------------
    # STEP 6: ARM MOTORS
    # --------------------------------------------------------------------------

    log_event(
        "ARMING",
        "Sending ARM command (MAV_CMD_COMPONENT_ARM_DISARM = 1)..."
    )

    m.mav.command_long_send(
        m.target_system,
        m.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1,
        0,
        0,
        0,
        0,
        0,
        0
    )

    m.motors_armed_wait()

    check_pixhawk_status(m)

    log_event(
        "ARMING",
        "CONFIRMED: Motors are ARMED!"
    )

    time.sleep(1.0)

    # --------------------------------------------------------------------------
    # STEP 7: TAKEOFF TO TARGET ALTITUDE
    # --------------------------------------------------------------------------

    log_event(
        "TAKEOFF",
        f"Sending NAV_TAKEOFF command to "
        f"{TARGET_ALT_FEET:.2f} ft "
        f"({TARGET_ALT_METERS:.2f} m)..."
    )

    m.mav.command_long_send(
        m.target_system,
        m.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        TARGET_ALT_METERS
    )

    current_alt = 0.0

    climb_start = time.time()

    max_climb_time = max(
        10.0,
        TARGET_ALT_METERS * 4.0
    )

    while (time.time() - climb_start) < max_climb_time:

        check_pixhawk_status(m)

        msg = m.recv_match(
            type="GLOBAL_POSITION_INT",
            blocking=True,
            timeout=0.5
        )

        if msg:
            current_alt = msg.relative_alt / 1000.0

        alt_ft = current_alt * 3.28084

        log_event(
            "CLIMB",
            f"Ascending -> Current Alt: "
            f"{current_alt:.2f} m "
            f"({alt_ft:.1f} ft) / "
            f"Target: {TARGET_ALT_FEET:.1f} ft"
        )

        snap_photo(
            picam2,
            "CLIMB",
            f"CLIMBING | Alt: "
            f"{alt_ft:.1f}ft "
            f"({current_alt:.2f}m)"
        )

        if current_alt >= TARGET_ALT_METERS * 0.90:

            log_event(
                "CLIMB",
                f"TARGET REACHED: Drone reached "
                f"{alt_ft:.1f} ft "
                f"({current_alt:.2f} m)!"
            )

            break

    # --------------------------------------------------------------------------
    # STEP 8: HOVER AT TARGET ALTITUDE
    # --------------------------------------------------------------------------

    log_event(
        "HOVER",
        f"Holding steady hover at "
        f"{TARGET_ALT_FEET:.1f} ft "
        f"for {HOVER_SECONDS} seconds..."
    )

    hover_start = time.time()

    while (time.time() - hover_start) < HOVER_SECONDS:

        check_pixhawk_status(m)

        msg = m.recv_match(
            type="GLOBAL_POSITION_INT",
            blocking=False
        )

        if msg:

            current_alt = msg.relative_alt / 1000.0
            alt_ft = current_alt * 3.28084

            remaining = max(
                0.0,
                HOVER_SECONDS - (time.time() - hover_start)
            )

            log_event(
                "HOVER",
                f"Hovering -> Alt: "
                f"{current_alt:.2f} m "
                f"({alt_ft:.1f} ft) | "
                f"Time left: {remaining:.1f}s"
            )

            snap_photo(
                picam2,
                "HOVER",
                f"HOVERING | Alt: "
                f"{alt_ft:.1f}ft "
                f"({current_alt:.2f}m)"
            )

            time.sleep(0.2)

    # --------------------------------------------------------------------------
    # STEP 9: SWITCH TO LAND MODE AND MONITOR DESCENT
    # --------------------------------------------------------------------------

    log_event(
        "LAND",
        "Commanding flight mode change to LAND (Mode 9)..."
    )

    m.mav.set_mode_send(
        m.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        9
    )

    time.sleep(0.5)

    check_pixhawk_status(m)

    while True:

        check_pixhawk_status(m)

        if not m.motors_armed():
            log_event("LAND", "TOUCHDOWN CONFIRMED: Motors automatically DISARMED on ground!")
            break
        
        hb = m.recv_match(
            type="HEARTBEAT",
            blocking=False
        )
        
        if hb and not (
            hb.base_mode
            & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        ):

            log_event(
                "LAND",
                "TOUCHDOWN CONFIRMED: "
                "Motors automatically DISARMED on ground!"
            )

            break

        msg = m.recv_match(
            type="GLOBAL_POSITION_INT",
            blocking=False
        )

        if msg:

            current_alt = msg.relative_alt / 1000.0
            alt_ft = current_alt * 3.28084

            log_event(
                "DESCENT",
                f"Descending -> Current Alt: "
                f"{current_alt:.2f} m "
                f"({alt_ft:.1f} ft)"
            )

        snap_photo(
            picam2,
            "DESCENT",
            f"LANDING | Alt: "
            f"{alt_ft:.1f}ft "
            f"({current_alt:.2f}m)"
        )

        time.sleep(0.2)

    # --------------------------------------------------------------------------
    # STEP 10: AFTER-LANDING PHOTO
    # --------------------------------------------------------------------------

    time.sleep(1.5)

    alt_m, alt_ft, sats, fix = get_telemetry_snapshot(m)

    log_event(
        "POST-LAND",
        f"Ground Telemetry -> "
        f"Final Alt: {alt_m:.2f}m | "
        f"Sats: {sats}"
    )

    snap_photo(
        picam2,
        "AFTER_LANDING",
        f"AFTER LANDING | Disarmed | "
        f"Final Alt: {alt_ft:.1f}ft",
        force=True
    )


except KeyboardInterrupt:

    log_event(
        "ABORT",
        "Mission interrupted manually by user (Ctrl+C)!"
    )


except Exception as e:

    log_event(
        "ERROR",
        f"Unexpected exception occurred: {e}"
    )


finally:

    check_pixhawk_status(m)

    picam2.stop()

    log_event(
        "SHUTDOWN",
        f"Camera stopped. Saved {photo_count} total photos "
        f"& detailed log in '{PHOTO_DIR}/'"
    )

    log_event(
        "SHUTDOWN",
        "=== FIRST HOVER MISSION FINISHED ==="
    )

    log_file.close()
