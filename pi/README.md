# pi/: Raspberry Pi 4 side of the prototype rover

Full walkthrough: `docs/prototype/MANUAL.md` (chapters 7 to 10). Quick map of this folder:

| Path | What it is | Tested here? |
|---|---|---|
| `setup.sh` | Ubuntu 24.04 + ROS 2 Jazzy + Nav2 + slam_toolbox + YDLIDAR driver + udev | No (needs a Pi) |
| `aegis_bringup/aegis_bringup/bridge_core.py` | Heartbeat, velocity, status and wheel odometry for the V5 link (no ROS) | Yes, `pytest pi/tests` |
| `aegis_bringup/aegis_bringup/vex_bridge.py` | ROS 2 node around `bridge_core` (`/cmd_vel` in, `/odom` and TF out) | No |
| `aegis_bringup/launch/` | `bringup` (bridge + lidar), `mapping` (+ slam_toolbox), `navigation` (+ Nav2) | Syntax only |
| `aegis_bringup/config/` | `nav2_params.yaml`, `slam_params.yaml`, `ydlidar.yaml` | YAML parses only |
| `webui/` | Lab map + click-to-waypoint page (`server.py`), planner (`navcore.py`), simulator (`simrobot.py`) | Yes in sim mode |
| `udev/`, `systemd/`, `find_vex_port.sh` | Stable `/dev/vex_drive` name, optional auto-start | No |

Try the UI on the Mac right now, no robot needed:

```bash
pip install aiohttp pillow numpy pyyaml
python3 pi/webui/server.py --backend sim      # then open http://localhost:8080
python3 -m pytest pi/tests                     # planner, bridge and simulator tests
```
