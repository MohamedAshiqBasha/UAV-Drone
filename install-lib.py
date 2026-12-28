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


//The Pi 3B+ only has 1 GB of RAM, and pupil-apriltags has no prebuilt ARM wheel on PyPI—so pip tries to compile C++ code from scratch, fills up all 1 GB of RAM, and freezes the Pi.

//1. Reboot and increase swap memory (prevents future freezes)

Unplug and replug the power to unfreeze your Pi, then increase the swap file from 100 MB to 2048 MB (2 GB) so it never locks up during builds:


sudo dphys-swapfile swapoff
sudo sed -i 's/CONF_SWAPSIZE=100/CONF_SWAPSIZE=2048/' /etc/dphys-swapfile
sudo dphys-swapfile setup
sudo dphys-swapfile swapon
