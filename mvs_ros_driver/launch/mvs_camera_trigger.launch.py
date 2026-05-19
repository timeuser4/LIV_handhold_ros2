import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory("mvs_ros_driver")
    config_path = os.path.join(pkg_dir, "config", "left_camera_trigger.yaml")

    mvs_node = Node(
        package="mvs_ros_driver",
        executable="grabImgWithTrigger",
        name="mvs_camera_trigger",
        arguments=[config_path],
        output="screen",
        respawn=True,
    )

    return LaunchDescription([mvs_node])
