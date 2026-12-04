#!/usr/bin/env bash
# Raspberry Pi 4 (4 GB or more) setup for the rover. Run on a fresh Ubuntu 24.04 Server (64-bit) as the normal user:
#   git clone <repo> ~/aegis && cd ~/aegis/pi && ./setup.sh
# Safe to re-run. UNTESTED on a real Pi: read it first, run it step by step the first time.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[ "$(uname -m)" = "aarch64" ] || echo "WARNING: not 64-bit ARM; ROS 2 Jazzy binaries need aarch64 Ubuntu 24.04."
grep -q "24.04" /etc/os-release || echo "WARNING: this script targets Ubuntu 24.04 (ROS 2 Jazzy)."

echo "== 1/7 swap (colcon builds need it on a Pi 4)"
if ! swapon --show | grep -q swap; then sudo fallocate -l 2G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile && echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab; fi

echo "== 2/7 apt sources: Ubuntu-for-Pi images can lack the updates/backports suites ROS needs"
sudo apt-get update
sudo apt-get install -y software-properties-common curl
sudo add-apt-repository -y universe
for suite in noble-updates noble-backports; do
  grep -rqs "$suite" /etc/apt/sources.list /etc/apt/sources.list.d || echo "deb http://ports.ubuntu.com/ubuntu-ports $suite main restricted universe multiverse" | sudo tee -a /etc/apt/sources.list.d/ros-needs.list
done

echo "== 3/7 ROS 2 Jazzy"
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=arm64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt-get update
sudo apt-get install -y ros-jazzy-ros-base ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-nav2-simple-commander python3-colcon-common-extensions python3-rosdep python3-serial python3-pip python3-numpy python3-yaml python3-pil \
  ros-jazzy-rplidar-ros

echo "== 4/7 web UI dependencies"
pip3 install --break-system-packages aiohttp

echo "== 5/7 LiDAR driver (YDLIDAR). Needs the YDLidar-SDK first. Check the repo README if the Jazzy build fails."
mkdir -p "$REPO/pi/ws/src"
if [ ! -d "$REPO/pi/ws/src/YDLidar-SDK" ]; then
  git clone --depth 1 https://github.com/YDLIDAR/YDLidar-SDK.git "$REPO/pi/ws/src/YDLidar-SDK"
  (cd "$REPO/pi/ws/src/YDLidar-SDK" && mkdir -p build && cd build && cmake .. && make -j2 && sudo make install)
fi
[ -d "$REPO/pi/ws/src/ydlidar_ros2_driver" ] || git clone --depth 1 https://github.com/YDLIDAR/ydlidar_ros2_driver.git "$REPO/pi/ws/src/ydlidar_ros2_driver"
ln -sfn "$REPO/pi/aegis_bringup" "$REPO/pi/ws/src/aegis_bringup"

echo "== 6/7 build (slow on a Pi 4: 10 to 25 minutes, -j1 to avoid running out of memory)"
source /opt/ros/jazzy/setup.bash
(cd "$REPO/pi/ws" && colcon build --symlink-install --parallel-workers 1)
grep -q "aegis/pi/ws/install" ~/.bashrc || printf 'source /opt/ros/jazzy/setup.bash\nsource %s/pi/ws/install/setup.bash\nexport PYTHONPATH=%s/firmware/pi_link:$PYTHONPATH\n' "$REPO" "$REPO" >> ~/.bashrc

echo "== 7/7 serial access and udev"
sudo usermod -aG dialout "$USER"
sudo cp "$REPO/pi/udev/99-vex.rules" /etc/udev/rules.d/ && sudo udevadm control --reload-rules
echo "Done. Log out and back in (dialout group), plug in the V5 Brain, run pi/find_vex_port.sh, then edit udev/99-vex.rules if the interface number differs."
echo "Optional services: sudo cp pi/systemd/*.service /etc/systemd/system/ (edit paths/user first), then systemctl enable --now aegis-nav aegis-webui"
