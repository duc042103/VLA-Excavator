"""Receive raw samples only. This node has no serial command path."""
import rclpy
import serial
from rclpy.node import Node
from rds_interfaces.msg import CylinderTelemetry
from .telemetry import Stream


class Reader(Node):
    def __init__(self):
        super().__init__('stm32_reader')
        port = self.declare_parameter('port', '').value
        if not port:
            raise ValueError('Select a serial port for this machine')
        self.dev = serial.Serial(port, 115200, timeout=0, exclusive=True)
        self.stream = Stream()
        self.pub = self.create_publisher(CylinderTelemetry, 'sensors/raw', 10)
        self.timer = self.create_timer(0.005, self.poll)

    def poll(self):
        before = self.stream.invalid
        for seq, ms, enc, pressure in self.stream.feed(self.dev.read(4096)):
            msg = CylinderTelemetry()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.sequence, msg.sample_ms = seq, ms
            msg.encoder_adc, msg.pressure_adc = enc, pressure
            self.pub.publish(msg)
        if before != self.stream.invalid:
            self.get_logger().warning(f'Invalid sensor frames: {self.stream.invalid}')


def main(args=None):
    rclpy.init(args=args)
    node = Reader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.dev.close()
        node.destroy_node()
        rclpy.try_shutdown()
