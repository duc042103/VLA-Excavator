# VLA-Excavator | RDS

ROS 2 Humble workspace for two RC4WD 4200XL excavators. One carries a bucket and the other carries a breaker. The workspace accepts operator commands, reads sensor frames and offers two ways to drive a simulated arm. No submodules are needed.

| Directory | Contents |
| --- | --- |
| [rds_control](ros2_ws/src/rds_control) | Fleet launch, joystick and TERA replay inputs, command filtering, serial reader and optional simulation bridge |
| [rds_interfaces](ros2_ws/src/rds_interfaces/msg) | Normalized operator intent and raw sensor messages |
| [rds_hardware](ros2_ws/src/rds_hardware) | OPERA-derived ros2_control simulation plugin, xacro macro and example controller configuration |
| [deltacan](ros2_ws/src/deltacan) | TERA message package for ROS 2 bag compatibility |
| [firmware/stm32](firmware/stm32) | Portable C frame encoder for six ADC samples |
| [tests](tests) | Offline tests and a ROS 2 smoke test |
| [Integration notes](docs/integration.md) | Receiver mapping, simulator connections and STM32 frame format |
| [Source provenance](docs/upstream.md) | Imported code, changes, licensing and pinned upstream files |

## Run the offline tests

From the repository root with Python 3, pytest, PyYAML, GCC and G++ installed, run

```bash
python3 -m pytest -q tests/test_rds.py
```

## Build and exercise ROS 2

Use an Ubuntu 22.04 host with ROS 2 Humble, initialized rosdep and colcon. Use an isolated ROS domain with no hardware subscribers for the smoke test.

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=67
ros2 launch rds_control fleet.launch.py
```

In a second terminal at the repository root, run

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=67
python3 tests/ros_smoke.py
```

The smoke test publishes synthetic joystick samples to each robot in turn. It checks the inactive robot, the breaker flag and return to idle. The default launch only publishes normalized intent. Serial ports are empty and the simulation bridge requires an explicit profile.

## Integration status

The existing Blender scene and Isaac Sim assets remain external. Attach the simulation topics to the existing articulation. Confirm joint names, axis direction and the number of independently actuated boom joints there. The hardware reader expects the proposed RDS1 frame. Receiver decoding, board initialization, hydraulic calibration, physical actuator output and the LeRobot recorder are outside this workspace.
