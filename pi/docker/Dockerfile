# AEGIS ROS 2 Jazzy stack for a pi-top [4] (arm64 kernel, pi-topOS bullseye host).
# Build ON the Pi from the repo root:  docker compose -f pi/docker/compose.yaml build
# Official ros image is multi-arch; Docker picks arm64 on the 64-bit kernel.
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
      ros-jazzy-nav2-simple-commander ros-jazzy-rplidar-ros \
      python3-colcon-common-extensions python3-serial python3-numpy \
      python3-yaml python3-pil python3-aiohttp \
      git cmake build-essential \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /aegis
COPY pi/aegis_bringup /aegis/pi/ws/src/aegis_bringup
COPY firmware/pi_link /aegis/firmware/pi_link

# YDLIDAR driver (same as pi/setup.sh step 5). Remove if the lab uses RPLIDAR only.
RUN git clone --depth 1 https://github.com/YDLIDAR/YDLidar-SDK.git /tmp/sdk \
    && mkdir /tmp/sdk/build && cd /tmp/sdk/build && cmake .. && make -j2 && make install \
    && git clone --depth 1 https://github.com/YDLIDAR/ydlidar_ros2_driver.git /aegis/pi/ws/src/ydlidar_ros2_driver \
    && rm -rf /tmp/sdk

# -j1 so a 4 GB Pi does not run out of memory.
RUN . /opt/ros/jazzy/setup.sh && cd /aegis/pi/ws \
    && colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release

ENV PYTHONPATH=/aegis/firmware/pi_link
COPY pi/docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "aegis_bringup", "navigation.launch.py", "map:=/maps/lab.yaml"]
