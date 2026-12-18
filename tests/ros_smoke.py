"""Run after fleet.launch.py in an isolated ROS domain, without any hardware."""
from time import monotonic
import rclpy
from sensor_msgs.msg import Joy
from rds_interfaces.msg import ExcavatorCommand


def main():
    rclpy.init()
    node = rclpy.create_node('rds_smoke')
    latest = {}
    robots = ['bucket_excavator', 'breaker_excavator']
    pubs = {}
    for ns in robots:
        node.create_subscription(ExcavatorCommand, f'/{ns}/command',
                                 lambda m, key=ns: latest.update({key: m}), 1)
        pubs[ns] = node.create_publisher(Joy, f'/{ns}/joy', 1)

    def wait_for(predicate, target=None):
        deadline = monotonic() + 6
        while monotonic() < deadline:
            if target:
                msg = Joy()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.axes = [0.0, 0.5, 0.0, 0.0, 0.0, 0.0]
                msg.buttons = [1, 1]
                pubs[target].publish(msg)
            rclpy.spin_once(node, timeout_sec=0.02)
            if len(latest) == 2 and predicate():
                return
        raise AssertionError(f'Unexpected command state: {latest}')

    def idle():
        return all(not m.enabled and not m.strike and m.boom == 0 for m in latest.values())

    try:
        wait_for(idle)
        for ns, other in (robots, robots[::-1]):
            wait_for(lambda: latest[ns].enabled and latest[ns].boom > 0
                     and latest[ns].strike == (ns == 'breaker_excavator')
                     and not latest[other].enabled, ns)
            wait_for(idle)
        print('PASS: isolated commands, attachment selection and timeout')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
