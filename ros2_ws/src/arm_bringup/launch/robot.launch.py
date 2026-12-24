"""Robot driver: robot_state_publisher + ros2_control (real ESP32 or mock) + controllers."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_mock = LaunchConfiguration("use_mock_hardware")
    serial_port = LaunchConfiguration("serial_port")

    xacro_file = PathJoinSubstitution([FindPackageShare("arm_description"), "urdf", "arm.urdf.xacro"])
    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", xacro_file,
                     " use_mock_hardware:=", use_mock,
                     " serial_port:=", serial_port]),
            value_type=str)
    }
    controllers = PathJoinSubstitution([FindPackageShare("arm_bringup"), "config", "controllers.yaml"])

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[robot_description], output="screen")
    cm = Node(package="controller_manager", executable="ros2_control_node",
              parameters=[robot_description, controllers], output="screen")

    def spawner(name):
        return Node(package="controller_manager", executable="spawner",
                    arguments=[name, "--controller-manager", "/controller_manager"])

    jsb = spawner("joint_state_broadcaster")
    # start arm/gripper controllers only after joint_state_broadcaster is up
    after_jsb = RegisterEventHandler(OnProcessExit(
        target_action=jsb, on_exit=[spawner("arm_controller"), spawner("gripper_controller")]))

    return LaunchDescription([
        DeclareLaunchArgument("use_mock_hardware", default_value="false",
                              description="true = no ESP32, simulate joints"),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB0"),
        rsp, cm, jsb, after_jsb,
    ])
