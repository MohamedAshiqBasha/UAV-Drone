from picamera2 import Picamera2
from libcamera import controls
import time

cam = Picamera2()
config = cam.create_still_configuration()
cam.configure(config)

cam.start()

# Enable continuous autofocus (or use AfModeEnum.Auto + cam.autofocus_cycle() for single-shot focus)
cam.set_controls({"AfMode": controls.AfModeEnum.Continuous})
time.sleep(2)  # Give autofocus and auto-exposure time to settle

cam.capture_file("photo_v3.jpg")
cam.stop()
