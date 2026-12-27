import time
from pymavlink import mavutil

# 1. Connect to Pixhawk
m = mavutil.mavlink_connection('/dev/serial0', baud=921600)
m.wait_heartbeat()
print("Connected to Pixhawk!")

# 2. Switch to STABILIZE mode (mode 0) so GPS lock isn't required indoors
m.mav.set_mode_send(
    m.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    0  # 0 = STABILIZE
)
time.sleep(1)

# 3. Send ARM command (0 = disarm, 1 = arm)
print("Arming motors (zero throttle)...")
m.mav.command_long_send(
    m.target_system,
    m.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0,
    1, 0, 0, 0, 0, 0, 0
)

# Wait for confirmation
ack = m.recv_match(type='COMMAND_ACK', blocking=True, timeout=5)
print("Arm Result:", ack)

# Let motors spin at idle for 3 seconds
time.sleep(3)

# 4. Disarm motors
print("Disarming...")
m.mav.command_long_send(
    m.target_system,
    m.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0,
    0, 0, 0, 0, 0, 0, 0
)
print("Done!")
