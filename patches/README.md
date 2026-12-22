# Patches for vendored upstream packages

`ros2_ws/src/` is gitignored (each package carries its own `.git`), so these
diffs are the only record of changes this stack depends on. **A fresh
`git clone` of the upstream repos will not build or will misbehave without
them.**

## Setup on a new board

```bash
cd ros2_ws/src
git clone https://github.com/JaumeMasia/jetbot_pro_ros2.git
git clone https://github.com/Slamtec/rplidar_ros.git -b ros2

cd jetbot_pro_ros2
git apply ../../../patches/jetbot_pro_ros2-jazzy-fixes.patch

# then, inside the container:
#   colcon build
```

Verify with `git -C ros2_ws/src/jetbot_pro_ros2 status --short`, which should
show exactly:

```
 M include/jetbot_pro_ros2/jetbot.hpp
 M src/jetbot.cpp
```

## `jetbot_pro_ros2-jazzy-fixes.patch`

Captured against upstream `b6360694` ("update") on
`https://github.com/JaumeMasia/jetbot_pro_ros2.git`. Two unrelated fixes:

1. **`include/jetbot_pro_ros2/jetbot.hpp` — build fix.**
   `tf2_geometry_msgs/tf2_geometry_msgs.h` -> `.hpp`. ROS 2 Jazzy renamed the
   header; upstream still has the old name and **will not compile** against
   Jazzy without this.

2. **`src/jetbot.cpp` — dropped `SetParams`.**
   `SetParams` (which pushes the odometry correction factors to the firmware)
   was sent once, 20 ms after opening the serial port, fire-and-forget with no
   ack. The RP2040 is often still settling after USB CDC-ACM enumeration, so it
   was frequently dropped — the calibration then silently did not apply, which
   looks exactly like an uncalibrated robot. Now waits 500 ms and retries 5x
   (`SetParams` is idempotent).

`rplidar_ros` needs no patch — it builds clean at `24cc9b6d`.

## Better long-term fix

Fork `jetbot_pro_ros2`, commit both changes, and clone the fork instead of
re-applying a patch by hand on every board. Not done yet.

## Known upstream bugs, deliberately NOT patched

- `sp_timeout` units bug: the command-timeout safety stop is effectively
  disabled (~1000 s instead of ~1 s). **Killing the terminal does not stop the
  robot** — always send an explicit zero velocity, or cancel the Nav2 action.
- `cmd_callback`: `velocity.y = msg->linear.x` typo (harmless for differential
  drive, would break holonomic use).
- `serial_task()`'s thread is never joined — cosmetic crash on shutdown.
