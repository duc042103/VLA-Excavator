"""Optional four-axis simulation output. Use in place of the controller manager."""
from time import monotonic_ns
import yaml
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rds_interfaces.msg import ExcavatorCommand
from .response import SimArm


class Bridge(Node):
    def __init__(self):
        super().__init__('sim_bridge')
        path = self.declare_parameter('profile', '').value
        self.tool = self.declare_parameter('attachment', '').value
        if not path or self.tool not in ('bucket', 'breaker'):
            raise ValueError('Supply profile path and attachment')
        with open(path, encoding='utf-8') as stream:
            self.arm = SimArm(yaml.safe_load(stream))
        self.names = self.declare_parameter(
            'joints', ['swing_joint', 'boom_joint', 'arm_joint', 'tool_joint']).value
        if len(set(self.names)) != 4 or len(self.names) != 4 or not all(self.names):
            raise ValueError('Provide four distinct joint names')
        self.last = None
        self.tick_ns = self.arrival = monotonic_ns()
        self.pub = self.create_publisher(JointState, 'sim/joint_command', 1)
        self.sub = self.create_subscription(ExcavatorCommand, 'command', self.accept, 1)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.01, self.step, clock=self.steady)

    def accept(self, msg):
        self.last = msg if msg.attachment == self.tool else None
        self.arrival = monotonic_ns()

    def step(self):
        now, steady = self.get_clock().now(), monotonic_ns()
        dt = (steady - self.tick_ns) / 1e9
        self.tick_ns = steady
        age = steady - self.arrival
        if self.last is not None:
            stamp = self.last.header.stamp
            source_age = now.nanoseconds - (stamp.sec * 10**9 + stamp.nanosec)
            if source_age < 0:
                self.last = None
            age = max(age, source_age)
        out = JointState()
        out.header.stamp = now.to_msg()
        out.name = self.names
        out.velocity = list(self.arm.step(self.last, age, dt))
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
