from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def build(context):
    with open(LaunchConfiguration('fleet').perform(context), encoding='utf-8') as stream:
        fleet = yaml.safe_load(stream)
    nodes, ports = [], set()
    for ns, params in fleet.items():
        port = params.pop('serial_port')
        if port:
            path = Path(port).resolve()
            if path in ports:
                raise ValueError('Each STM32 requires its own serial device')
            ports.add(path)
            nodes.append(Node(package='rds_control', executable='stm32_reader',
                              namespace=ns, parameters=[{'port': port}]))
        nodes.append(Node(package='rds_control', executable='teleop',
                          namespace=ns, parameters=[params]))
    return nodes


def generate_launch_description():
    default = Path(get_package_share_directory('rds_control')) / 'config' / 'fleet.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('fleet', default_value=str(default)),
        OpaqueFunction(function=build),
    ])
