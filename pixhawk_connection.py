from pymavlink import mavutil
m = mavutil.mavlink_connection('/dev/serial0', baud=921600)
print('Waiting...')
m.wait_heartbeat()
print('Connected! System:', m.target_system)
