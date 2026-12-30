import time
import math
import cv2
import numpy as np
from picamera2 import Picamera2

WIDTH, HEIGHT = 640, 480
HFOV = math.radians(66.0)
VFOV = math.radians(41.0)
TAG_ID = 0

# Start Camera Module 3
picam2 = Picamera2()
config = picam2.create_preview_configuration(main={"size": (WIDTH, HEIGHT), "format": "RGB888"})
picam2.configure(config)
picam2.start()
picam2.set_controls({"AfMode": 2})

# OpenCV 4.6 AprilTag Detector (No ArucoDetector used!)
aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
aruco_params = cv2.aruco.DetectorParameters_create()

print("Camera active! Hold apriltag_0.png under the lens...")
try:
    while True:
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
                    print(f"TAG DETECTED! X: {math.degrees(angle_x):.1f} deg | Y: {math.degrees(angle_y):.1f} deg")

        time.sleep(0.05)
except KeyboardInterrupt:
    picam2.stop()
    print("Stopped.")
