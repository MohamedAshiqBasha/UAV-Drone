import time
import math
import cv2
import numpy as np
from picamera2 import Picamera2
from pymavlink import mavutil

# --- USER SETTINGS ---
SERIAL_PORT = '/dev/serial0'
BAUD_RATE = 921600
TAG_ID = 0

# Camera Module 3 (640x480 mode) approximate FOV in radians
HFOV = math.radians(66.0)
VFOV = math.radians(41.0)
WIDTH, HEIGHT = 640, 480

# 1. Connect to Pixhawk
print("Connecting to Pixhawk...")
m = mavutil.mavlink_connection(SERIAL_PORT, baud=BAUD_RATE)
m.wait_heartbeat()
print("Connected to Pixhawk!")

# 2. Start Camera Module 3
picam2 = Picamera2()
config = picam2.create_preview_configuration(main={"size": (WIDTH, HEIGHT), "format": "RGB888"})
picam2.configure(config)
picam2.start()
picam2.set_controls({"AfMode": 2})

# 3. Initialize OpenCV's built-in AprilTag (tag36h11) Detector
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
aruco_params = cv2.aruco.DetectorParameters()
detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

print(f"Scanning for AprilTag (tag36h11) ID {TAG_ID}...")
try:
    while True:
        frame = picam2.capture_array()
        gray = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)

        corners, ids, _ = detector.detectMarkers(gray)

        if ids is not None:
            for i, marker_id in enumerate(ids.flatten()):
                if int(marker_id) == TAG_ID:
                    # Calculate center of the 4 tag corners
                    pts = corners[i][0]
                    cx = float(np.mean(pts[:, 0]))
                    cy = float(np.mean(pts[:, 1]))

                    # Convert pixel offset from image center to angles (radians)
                    angle_x = ((cx - (WIDTH / 2.0)) / (WIDTH / 2.0)) * (HFOV / 2.0)
                    angle_y = ((cy - (HEIGHT / 2.0)) / (HEIGHT / 2.0)) * (VFOV / 2.0)

                    # Send LANDING_TARGET message to ArduCopter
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
                    print(f"Tag {TAG_ID} locked | angle_x: {math.degrees(angle_x):.1f} deg, angle_y: {math.degrees(angle_y):.1f} deg")

        time.sleep(0.03)
except KeyboardInterrupt:
    picam2.stop()
    print("Stopped.")


#python3 -c "import cv2; d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11); img = cv2.aruco.generateImageMarker(d, 0, 1000); img = cv2.copyMakeBorder(img, 150, 150, 150, 150, cv2.BORDER_CONSTANT, value=255); cv2.imwrite('apriltag_0.png', img); print('Saved apriltag_0.png!')"


#scp pi@raspberrypi.local:~/apriltag_0.png .


#python3 -c "import cv2; d = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11); img = cv2.aruco.drawMarker(d, 0, 1000); img = cv2.copyMakeBorder(img, 150, 150, 150, 150, cv2.BORDER_CONSTANT, value=255); cv2.imwrite('apriltag_0.png', img); print('Saved apriltag_0.png')"
