import time
from pymavlink import mavutil

# --- FLIGHT SETTINGS ---
SERIAL_PORT = '/dev/serial0'
BAUD_RATE = 921600
TARGET_ALT_METERS = 1.52  # 5 feet = 1.52 meters
HOVER_SECONDS = 5         # Time to hover at 5 feet before landing

# 1. Connect to Pixhawk
print("Connecting to Pixhawk...")
m = mavutil.mavlink_connection(SERIAL_PORT, baud=BAUD_RATE, source_system=1, source_component=191)
m.wait_heartbeat()
print("Connected to Pixhawk!")

# 2. Switch to GUIDED mode (ArduCopter mode 4)
print("Switching to GUIDED mode...")
m.mav.set_mode_send(
    m.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    4
)
time.sleep(1)

# 3. Arm motors
print("Arming motors...")
m.mav.command_long_send(
    m.target_system,
    m.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0,
    1, 0, 0, 0, 0, 0, 0
)

# Wait until Pixhawk confirms it is armed
m.motors_armed_wait()
print("Motors ARMED!")
time.sleep(1)

# 4. Takeoff to 5 feet (1.52 meters)
print(f"Taking off to 5 feet ({TARGET_ALT_METERS}m)...")
m.mav.command_long_send(
    m.target_system,
    m.target_component,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
    0,
    0, 0, 0, 0, 0, 0, TARGET_ALT_METERS
)

# Monitor altitude until the drone reaches ~5 feet
while True:
    msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
    current_alt = msg.relative_alt / 1000.0  # Convert millimeters to meters
    print(f"Altitude: {current_alt:.2f} m ({current_alt * 3.28084:.1f} ft)")
    if current_alt >= TARGET_ALT_METERS * 0.90:  # Reached 90% of target height
        print("Reached 5 feet! Hovering...")
        break
    time.sleep(0.2)

# 5. Hold at 5 feet
time.sleep(HOVER_SECONDS)

# 6. Switch to LAND mode (ArduCopter mode 9)
print("Landing back at starting position...")
m.mav.set_mode_send(
    m.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    9
)

# Wait until the drone touches down and disarms automatically
m.motors_disarmed_wait()
print("Landed and DISARMED! First flight complete.")
