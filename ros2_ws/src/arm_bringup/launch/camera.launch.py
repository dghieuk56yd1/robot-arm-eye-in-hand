"""Wrist USB camera (usb_cam)."""
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare("arm_bringup"), "config", "camera.yaml"])
    return LaunchDescription([
        Node(package="usb_cam", executable="usb_cam_node_exe", name="wrist_camera",
             parameters=[params],
             remappings=[("image_raw", "/camera/image_raw"),
                         ("image_raw/compressed", "/camera/image_raw/compressed"),
                         ("image_raw/compressedDepth", "/camera/image_raw/compressedDepth"),
                         ("image_raw/theora", "/camera/image_raw/theora"),
                         ("camera_info", "/camera/camera_info")],
             output="screen"),
    ])
