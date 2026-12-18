# Adapted from droneslab/tera-simulation Sim_Msg_Handler/deltacan_node.py
# Apache-2.0. Replace the fixed motion demo with gated, namespaced input.
from time import monotonic_ns

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from deltacan.msg import DeltaCan
from rds_interfaces.msg import ExcavatorCommand

from .control import CHANNELS, Gate


class ExcavatorCommandPublisher(Node):
    def __init__(self):
        super().__init__('excavator_command')
        defaults = dict(attachment='bucket', source='joy', axes=list(range(6)),
                        signs=[1]*6, deadman=0, strike_button=1,
                        deadband=0.05, timeout_ms=200)
        cfg = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.gate = Gate(**cfg)
        msg_type, topic = (Joy, 'joy') if self.gate.source == 'joy' else (DeltaCan, 'replay/delta')
        self.subscription = self.create_subscription(
            msg_type, topic, self.receive, qos_profile_sensor_data)
        self.publisher_ = self.create_publisher(ExcavatorCommand, 'command', 1)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1/30, self.publish_command, clock=self.steady)

    def receive(self, msg):
        self.gate.accept(msg, self.get_clock().now().nanoseconds, monotonic_ns())

    def publish_command(self):
        now = self.get_clock().now()
        intent = self.gate.sample(now.nanoseconds, monotonic_ns())
        msg = ExcavatorCommand()
        stamp = intent.stamp_ns if intent.enabled else now.nanoseconds
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        msg.attachment = self.gate.attachment
        msg.enabled, msg.strike = intent.enabled, intent.strike
        for key, value in zip(CHANNELS, intent.values):
            setattr(msg, key, value)
        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ExcavatorCommandPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
