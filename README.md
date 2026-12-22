# JetBot on Arduino UNO Q (ROS 2 Jazzy)

Mapping, localization and autonomous navigation for a JetBot ROS AI Kit, running
on an Arduino UNO Q (4 GB). ROS 2 Jazzy runs in Docker, because the board's
Debian has no ROS 2 apt packages.

> **Safety: closing the terminal does not stop the robot.** The driver's command
> timeout is effectively disabled by an upstream bug. Know how to
> [stop it](#stopping-the-robot) before you drive.

## What you need

- Arduino UNO Q (4 GB) with Docker
- JetBot ROS AI Kit connected over USB:
  - `/dev/ttyACM0`: RP2040 motor and IMU controller
  - `/dev/ttyACM1`: RPLIDAR A1
- Optional: another computer with ROS 2 Jazzy and RViz on the same network

The container runs privileged, with host networking and access to `/dev`. Use it
on a network you trust.

## Setup

From the root of this repo, on the board:

```bash
mkdir -p ros2_ws/src ros2_ws/maps
cd ros2_ws/src
git clone https://github.com/JaumeMasia/jetbot_pro_ros2.git
git clone https://github.com/Slamtec/rplidar_ros.git -b ros2

cd jetbot_pro_ros2
git apply ../../../patches/jetbot_pro_ros2-jazzy-fixes.patch
cd ../../..

docker compose build
docker compose up -d
docker exec -it ros2_jazzy bash
```

Then, inside the container:

```bash
cd /ros2_ws
colcon build
source install/setup.bash
```

The patch is required. [patches/README.md](patches/README.md) explains why and
lists the upstream versions it was made against.

## Usage

Run each launch file in its own container shell
(`docker exec -it ros2_jazzy bash`), and run
`source /ros2_ws/install/setup.bash` in each one first.

**1. Start the base.** Always run this first:

```bash
ros2 launch /ros2_ws/launch/bringup.launch.py
```

**2. Build a map**, driving with the keyboard:

```bash
ros2 launch /ros2_ws/launch/slam.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run nav2_map_server map_saver_cli -f /ros2_ws/maps/my_map
```

Set `yaml_filename` in `ros2_ws/config/nav2_params.yaml` to
`/ros2_ws/maps/my_map.yaml`. Check `initial_pose` in the same file too: it sets
where the robot assumes it is on the map at startup.

**3. Navigate.** Stop SLAM first, because SLAM and localization both publish
`map -> odom`:

```bash
ros2 launch /ros2_ws/launch/localization.launch.py
ros2 launch /ros2_ws/launch/navigation.launch.py
```

Send a goal from RViz with the goal tool on `/goal_pose`. If the laser scan
doesn't line up with the map walls, set the pose again before driving.

### Stopping the robot

If Nav2 is running, cancel the goal. Otherwise, send a zero velocity:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

## Layout

| Path | Purpose |
|---|---|
| `Dockerfile`, `docker-compose.yml` | The ROS 2 container |
| `patches/` | Required driver fixes |
| `ros2_ws/launch/` | Bringup, SLAM, localization and navigation |
| `ros2_ws/config/` | EKF, slam_toolbox and Nav2 settings |
| `ros2_ws/scripts/sensor_conditioning.py` | Corrects gyro bias, wheel scale and scan timing. Required; bringup starts it |
| `ros2_ws/scripts/goal_pose_relay.py` | Passes RViz goals to Nav2 |
| `ros2_ws/scripts/scan_probe.py` | Shows what the lidar sees in front of the robot |

## Adapting it to your robot

- **Lidar direction:** it's mounted 180° rotated here, so `base_link -> laser`
  has a yaw of pi in `bringup.launch.py`. Change it if yours faces forward.
- **Wheel scale:** the correction in `sensor_conditioning.py` was measured on one
  robot. Drive a known distance and check yours.
- **Laser topic:** use `/scan_retimed`, not `/scan`, for anything that consumes
  scans.
- **Won't move?** Compare `/motor/lset` and `/motor/lvel`. If the setpoint is
  non-zero but the velocity is zero, check the battery first.

## License

[MIT](LICENSE). The drivers you clone into `ros2_ws/src/` are separate projects
with their own licenses.
