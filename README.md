# Checkpoint 4 — TF for ROS 2

Multi-robot simulation and TF-based chase. ROS 2 Jazzy + Gazebo Harmonic.

## Packages

| Package | Description |
|---|---|
| `barista_robot_description` | Parameterized xacro model, multi-robot launch (`barista_two_robots.launch.py`) |
| `robot_chase` | C++ node — Rick chases Morty via TF lookup + proportional control |

## Run

```bash
# Launch both robots
ros2 launch barista_robot_description barista_two_robots.launch.py

# Start chase
ros2 run robot_chase robot_chase

# Drive Morty
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/morty/cmd_vel
```

## Git Tags

- `multiple-robots` — Task 1 (two namespaced robots, independent control)
- `robot-chase` — Task 2 (TF-based pursuit with safe-distance stop)

## Author

Dennis Gicheru
