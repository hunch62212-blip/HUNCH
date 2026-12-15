# Running the ROS 2 stack on the pi-top [4]

Facts checked on the Pi (read-only): Raspberry Pi 4, 4 GB RAM, 17 GB free disk,
Raspbian 11 bullseye, kernel `aarch64`, but userland is 32-bit (`getconf LONG_BIT`=32, dpkg `armhf`).
Docker is not installed yet. No USB serial devices were plugged in at check time.

## Why `pi/setup.sh` cannot run here
It installs ROS 2 Jazzy from apt for Ubuntu Noble `arm64`. Jazzy has no bullseye or armhf
packages (arm64 is Tier 1, arm32 is Tier 3:
[ROS docs](https://docs.ros.org/en/jazzy/How-To-Guides/Installing-on-Raspberry-Pi.html)).

## Options
| Option | Hub (battery, fan, OLED, button) | Effort | Risk |
|---|---|---|---|
| A. ROS 2 in Docker (arm64 container) on pi-topOS | keeps working | low, about 1 hour, mostly the build | low |
| B. Reflash Ubuntu 24.04 on a second SD | hub packages unsupported | medium | loses battery/fan/OLED |
| C. pi-topOS 64-bit / bookworm upgrade | experimental, forum reports hub not detected on bookworm | high | can break a working 24/7 box |

Sources: [pi-topOS 64-bit page](https://knowledgebase.pi-top.com/knowledge/pi-topos-64-bit) (called experimental),
[forum thread](https://forum.pi-top.com/t/64-bit-pi-topos-and-packages/1508),
[ROS Jazzy docker images](https://discourse.openrobotics.org/t/ros-jazzy-docker-images/37879)
(official `ros:jazzy-*` is multi-arch, includes arm64v8).

## Recommendation: A, Docker
The kernel is already 64-bit, so an arm64 container runs natively (no emulation) even though
the host userland is armhf. The host stays untouched, so the hub, Tailscale and the watchdog keep working.
Keep B as a fallback: a second SD card with Ubuntu is a clean swap if Docker fails, and the
original card is never modified.

Known limits:
- Docker engine from the Docker bullseye apt repo is armhf; it can run arm64 images on the 64-bit kernel.
  Verify with `docker run --rm arm64v8/debian uname -m` (expect `aarch64`).
- Nav2 plus slam_toolbox on 4 GB is tight. The compose file caps the container at 2.8 GB.
  Add 1 GB swap on the host if the build or SLAM is killed by OOM.
- Build takes 20+ minutes on the Pi; image is roughly 3 to 4 GB.
- Docker adds a container log and image cache on the 17 GB disk: keep 6 GB free.
- Serial devices must exist on the host first (`pi/udev/99-vex.rules`, lidar rule), then are passed in.
- DDS needs host networking (set in compose). Do not run it while another ROS 2 node uses the same domain ID.

## Exact next commands (ask the main agent first, they change the Pi)
```
# 1. install Docker (official convenience script supports Raspbian bullseye)
curl -fsSL https://get.docker.com | sudo sh
sudo usermod -aG docker pi            # log out/in
# 2. prove arm64 containers run on the 32-bit userland
docker run --rm arm64v8/debian:bookworm-slim uname -m     # aarch64
# 3. copy udev rules, then build and start
sudo cp ~/aegis/pi/udev/99-vex.rules /etc/udev/rules.d/ && sudo udevadm control --reload
mkdir -p ~/maps && cd ~/aegis
docker compose -f pi/docker/compose.yaml build
docker compose -f pi/docker/compose.yaml up -d
# 4. check
docker compose -f pi/docker/compose.yaml exec aegis-nav bash -c 'source /entrypoint.sh true; ros2 node list'
```
Copy the repo's `pi/` and `firmware/pi_link` first (it is already in `~/aegis`).
The Dockerfile needs `firmware/pi_link` to exist; check with `ls ~/aegis/firmware`.

## Left to decide
- Lidar model (YDLIDAR vs RPLIDAR) and a udev rule for it (compose passes `/dev/ttyUSB0` for now).
- Whether `aegis-nav.service` is replaced by the compose `restart: unless-stopped`.
- Whether the web UI (`pi/webui`) also moves into the container or stays on the host.
