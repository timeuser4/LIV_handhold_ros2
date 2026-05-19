import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory("mvs_ros_driver")
    left_config = os.path.join(pkg_dir, "config", "left_camera_trigger.yaml")
    right_config = os.path.join(pkg_dir, "config", "right_camera_trigger.yaml")

    left_node = Node(
        package="mvs_ros_driver",
        executable="grabImgWithTrigger",
        name="left_camera",
        arguments=[left_config],
        output="screen",
        respawn=True,
    )

    right_node = Node(
        package="mvs_ros_driver",
        executable="grabImgWithTrigger",
        name="right_camera",
        arguments=[right_config],
        output="screen",
        respawn=True,
    )

    return LaunchDescription([left_node, right_node])
