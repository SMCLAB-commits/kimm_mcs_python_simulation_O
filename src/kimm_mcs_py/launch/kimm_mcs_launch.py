from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="kimm_mcs_py",
                executable="kimm_mcs_node",
                name="kimm_mcs_py",
                output="screen",
                parameters=[
                    # param for test
                    {"serial_port": "/dev/ttyUSB0"},
                    {"baud_rate": 57600},
                    {"simulation": True},
                    {"use_old_local_path": False},
                ],
            )
        ]
    )
