# 1. Update OS and install camera + OpenCV system packages
sudo apt update && sudo apt full-upgrade -y
sudo apt install -y python3-picamera2 python3-opencv python3-pip python3-venv

# 2. Create your project folder and virtual environment (with access to picamera2 & cv2)
mkdir -p ~/drone_vision && cd ~/drone_vision
python3 -m venv --system-site-packages venv
source venv/bin/activate

# 3. Install pymavlink, pyserial, and AprilTag detector
pip install --upgrade pip
pip install pymavlink pyserial pupil-apriltags
