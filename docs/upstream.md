# Upstream sources and changes

The workspace includes source files directly. The links below preserve the revisions used for review.

| Origin | Local implementation | Changes |
| --- | --- | --- |
| [PWRI OPERA zx200_control](https://github.com/pwri-opera/zx200_ros2/tree/9dde6787e02ca58870f71b9bfd06c3bddb33f2b1/zx200_control) | [rds_hardware](../ros2_ws/src/rds_hardware) | Adapted the C++ velocity and effort hardware classes and CMake build. Combined common code, removed COM3, applied per-robot topics and validated feedback by joint name. |
| [TERA deltacan](https://github.com/droneslab/tera-simulation/tree/7bcddf975d01b60fd2c96c617074c72fdc0c03e2/sim_ws/src/deltacan) | [deltacan](../ros2_ws/src/deltacan) | Kept the original package, build and message fields. Normalized whitespace and added a message comment. |
| [TERA Sim_Msg_Handler](https://github.com/droneslab/tera-simulation/blob/7bcddf975d01b60fd2c96c617074c72fdc0c03e2/sim_ws/src/Sim_Msg_Handler/Sim_Msg_Handler/deltacan_node.py) | [teleop.py](../ros2_ws/src/rds_control/rds_control/teleop.py) | Adapted the Python publisher and timer. Replaced hardcoded movement with validated input and a separate output message. |

See the [Apache 2.0 license](../LICENSES/Apache-2.0.txt) for the OPERA and TERA ROS package sources above. The TERA Unity scripts, AGX binaries, example robot geometry and machine-specific PID values are excluded. Sensor naming and actuator response are independent implementations. The original TERA publication is [Aluckal et al., SIMPAR 2025](https://doi.org/10.1109/SIMPAR62925.2025.10979147).

## Design references

| Design question | Source | Adaptation notes |
| --- | --- | --- |
| How can two machines share a scene? | [TERA sensor layout](https://github.com/droneslab/tera-simulation/blob/7bcddf975d01b60fd2c96c617074c72fdc0c03e2/excavator_config.yaml) and [topic naming](https://github.com/droneslab/tera-simulation/blob/7bcddf975d01b60fd2c96c617074c72fdc0c03e2/Unity/Excavator/Assets/Scripts/Excavator_Creator.cs) | Separate sensor and command topics by robot ID. The sample command subscriber uses a shared topic. |
| How should joystick input map to motion? | [TERA lookup tables](https://github.com/droneslab/tera-simulation/blob/7bcddf975d01b60fd2c96c617074c72fdc0c03e2/Unity/Excavator/Assets/Scripts/Utility.cs) and [command handling](https://github.com/droneslab/tera-simulation/blob/7bcddf975d01b60fd2c96c617074c72fdc0c03e2/Unity/Excavator/Assets/Scripts/ROS_Subscriber.cs) | Measure dead zones, signs and response times on the target machine. Check slew and boom swing separately. |
| Which commands should a recorder capture? | [TERA command fields](https://github.com/droneslab/tera-simulation/blob/7bcddf975d01b60fd2c96c617074c72fdc0c03e2/sim_ws/src/deltacan/msg/DeltaCan.msg) | Keep operator input separate from applied commands and measured joint motion. Match channels to the installed attachment. |
| How can tool motion and payload be evaluated? | [TERA tool transform](https://github.com/droneslab/tera-simulation/blob/7bcddf975d01b60fd2c96c617074c72fdc0c03e2/Unity/Excavator/Assets/Effector_Pose.cs) and [bucket load estimate](https://github.com/droneslab/tera-simulation/blob/7bcddf975d01b60fd2c96c617074c72fdc0c03e2/Unity/Excavator/Assets/Scripts/Excavator_Dynamics.cs) | Timestamp tool poses. Validate payload independently since joint reaction forces also include contact and acceleration. |
| How can a controller exchange commands and feedback? | [OPERA velocity interface](https://github.com/pwri-opera/zx200_ros2/blob/9dde6787e02ca58870f71b9bfd06c3bddb33f2b1/zx200_control/src/upper_arm_velocity_hardware.cpp) and [effort interface](https://github.com/pwri-opera/zx200_ros2/blob/9dde6787e02ca58870f71b9bfd06c3bddb33f2b1/zx200_control/src/upper_arm_effort_hardware.cpp) | Match feedback by joint name and use the target hardware transport. Joint effort and hydraulic pressure are different quantities. |
| How are planned trajectories executed? | [OPERA solver configuration](https://github.com/pwri-opera/zx200_ros2/blob/9dde6787e02ca58870f71b9bfd06c3bddb33f2b1/zx200_moveit_config/config/kinematics.yaml) and [trajectory controller](https://github.com/pwri-opera/zx200_ros2/blob/9dde6787e02ca58870f71b9bfd06c3bddb33f2b1/zx200_moveit_config/config/ros2_velocity_controllers.yaml) | Use the target robot's geometry, joint limits and measured gains. |
