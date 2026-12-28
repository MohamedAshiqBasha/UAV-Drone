from picamera2 import Picamera2
from libcamera import controls
import cv2
import time

# Initialize Camera Module 3
cam = Picamera2()
config = cam.create_preview_configuration(main={"format": "RGB888", "size": (640, 480)})
cam.configure(config)
cam.start()

# Turn on continuous autofocus and wait 2 seconds to focus
cam.set_controls({"AfMode": controls.AfModeEnum.Continuous})
time.sleep(2)

# Capture one frame as an OpenCV array and save it
frame = cam.capture_array()
cv2.imwrite("python_cam_test.jpg", frame)

print("Success! Captured frame with resolution:", frame.shape)
cam.stop()
