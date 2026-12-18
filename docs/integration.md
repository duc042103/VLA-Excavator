# RDS integration

## Operator input

Each machine uses its own prefix, `/bucket_excavator` or `/breaker_excavator`. The Jetson-side nodes use relative topics. Set one input per machine in [fleet.yaml](../ros2_ws/src/rds_control/config/fleet.yaml). A receiver adapter must publish stamped Joy samples using the same clock as the command node.

| Relative topic | ROS type | Meaning |
| --- | --- | --- |
| joy | sensor_msgs/Joy | Normalized FS-i6S receiver adapter or synthetic input |
| replay/delta | deltacan/DeltaCan | Alternative TERA input when source is delta |
| command | rds_interfaces/ExcavatorCommand | Operator intent published at 30 Hz |
| sensors/raw | rds_interfaces/CylinderTelemetry | STM32 acquisition when a serial port is selected |
| sim/joint_states | sensor_msgs/JointState | Feedback from the simulated articulation to the plugin |
| sim/joint_command | sensor_msgs/JointState | Simulation targets from exactly one command producer |

The six logical Joy axes are slew, boom, arm, tool curl or tilt, left track and right track. Defaults 0–5 are an example mapping. Confirm channel order and signs before collecting demonstrations. Button 0 is a hold-to-enable input. Button 1 requests impact only on the breaker. A missing or stale sample cancels the command. The software timeout of 200 ms and deadband of 0.05 are development defaults. A controller restart is needed after rewinding the input clock.

Delta replay reads fields by name because the wire message lists bucket before arm. Samples must have current, increasing timestamps, normalized channels and menableautonav equal to 1. Restamp old recordings during replay. The original demo's travel value of 3 is rejected. The replay path never enables hammer impacts. DeltaCan is a ROS message type, independent of the receiver or MCU transport.

## Simulation

**Direct teleoperation.** With the fleet launch running, start one optional bridge per robot. Example from the repository root in a sourced shell with the same domain ID

```bash
ros2 run rds_control sim_bridge --ros-args -r __ns:=/bucket_excavator \
  -p attachment:=bucket \
  -p profile:="$PWD/ros2_ws/src/rds_control/config/response_example.yaml"
```

Change both the namespace and attachment for the breaker. Override the string array parameter `joints` with actual joint names in slew, boom, arm, tool order. Connect the output velocity array in rad/s to the corresponding Isaac Sim articulation. The bridge runs on wall time and is intended for interactive simulation. Use `SimArm.step` with simulation time inside a deterministic recorder. The example curves are synthetic. Fit each direction and lag from observed joystick and motion data. Apply the deadband once in the input node. Track and strike requests remain separate fields on `command` for a scene-specific adapter.

**Controller manager.** For external joint controllers use [TopicSystem](../ros2_ws/src/rds_hardware/src/topic_system.cpp) instead of the direct bridge. Include [arm.ros2_control.xacro](../ros2_ws/src/rds_hardware/config/arm.ros2_control.xacro) inside the existing robot description and invoke the macro once for each independent robot description, for example

```xml
<xacro:include filename="$(find rds_hardware)/config/arm.ros2_control.xacro"/>
<xacro:rds_sim_system robot_ns="bucket_excavator" slew="swing_joint"
                       boom="boom_joint" arm="arm_joint" tool="tool_joint"/>
```

Match [controllers.yaml](../ros2_ws/src/rds_hardware/config/controllers.yaml) to the actual joints. Run a controller manager under the same namespace. The example velocity controller consumes `arm_controller/commands` in joint order. Effort mode requires an effort controller. The plugin reads positions and velocities by joint name, uses a steady arrival timeout of 200 ms and publishes zero requests when feedback is missing or invalid. Feedback stamps are not checked for replay. Configure a separate input timeout on the simulation consumer because stopped publishers cannot send zeros. This plugin uses ROS callbacks in the read loop and targets simulation.

Parallel cylinders that move one rigid link share one logical axis. If the existing model has two independent boom axes, extend the mapping and controller list before use. The four-axis example does not infer a second boom position.

## STM32 acquisition

One proposed NUCLEO-F446RE unit per machine supplies three analog AS5600 channels and three pressure channels. Use [rds_frame.h](../firmware/stm32/rds_frame.h) on a completed ADC snapshot. The board application must configure ADC scans, sample timing and USB serial, and transmit the returned byte count. The header has no board pin assignments. This is a proposed protocol for the host and firmware to share.

| Byte offsets | Little-endian payload |
| --- | --- |
| 0–3 | ASCII RDS1 |
| 4–7 | uint32 sample sequence |
| 8–11 | uint32 MCU time in milliseconds |
| 12–17 | Three uint16 encoder samples in boom, arm, tool order |
| 18–23 | Three uint16 pressure samples in the same order |
| 24–25 | CRC-16/CCITT-FALSE over bytes 0–23, initial 0xffff, polynomial 0x1021 |

Copy fleet.yaml outside the repo, assign a unique stable serial path per machine and launch with `fleet:=/absolute/path/to/fleet.yaml`. The reader uses 115200 baud and expects counts from 0 through 4095. Preserve both MCU time and host receipt time. Measure clock offset, drift, encoder zero, direction, wrap and pressure conversion before creating training observations. Slew feedback needs an independent source. No actual sensor calibration is assumed.
