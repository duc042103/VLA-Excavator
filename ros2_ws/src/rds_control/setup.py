from glob import glob
from setuptools import setup

setup(
    name='rds_control', version='0.1.0', packages=['rds_control'],
    maintainer='duc042103', maintainer_email='90989446+duc042103@users.noreply.github.com',
    description='RDS dual excavator control and acquisition',
    license='See package.xml and docs/upstream.md',
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rds_control']),
        ('share/rds_control', ['package.xml']),
        ('share/rds_control/config', glob('config/*.yaml')),
        ('share/rds_control/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'teleop = rds_control.teleop:main',
        'sim_bridge = rds_control.sim_bridge:main',
        'stm32_reader = rds_control.stm32_reader:main',
    ]},
)
