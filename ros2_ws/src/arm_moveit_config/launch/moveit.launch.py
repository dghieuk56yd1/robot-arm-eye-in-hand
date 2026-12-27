"""move_group + MoveIt Servo + RViz. Start arm_bringup/robot.launch.py first (or use full_system)."""
import copy

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_param_builder import ParameterBuilder
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("arm", package_name="arm_moveit_config")
        .robot_description(file_path="config/arm.urdf.xacro")
        .robot_description_semantic(file_path="config/arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    servo_params = {
        "moveit_servo": ParameterBuilder("arm_moveit_config").yaml("config/servo.yaml").to_dict()
    }

    move_group = Node(
        package="moveit_ros_move_group", executable="move_group", output="screen",
        parameters=[moveit_config.to_dict(), {"publish_robot_description_semantic": True}])

    # A Servo "speed" is only how far ahead of the arm it puts the next point, the arm really moves at
    # about a quarter of it: with the limits of joint_limits.yaml (kept for planning) the base could not
    # pass 0.45 rad/s. The real speed is limited in ibvs.yaml (max_joint_vel) and again in the ESP32.
    servo_limits = copy.deepcopy(moveit_config.joint_limits)
    for limit in servo_limits["robot_description_planning"]["joint_limits"].values():
        limit["max_velocity"] = 6.0

    servo = Node(
        package="moveit_servo", executable="servo_node_main", name="servo_node", output="screen",
        parameters=[servo_params,
                    moveit_config.robot_description,
                    moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics,
                    servo_limits])

    rviz = Node(
        package="rviz2", executable="rviz2", output="log",
        arguments=["-d", PathJoinSubstitution(
            [FindPackageShare("arm_moveit_config"), "config", "moveit.rviz"])],
        condition=IfCondition(LaunchConfiguration("rviz")),
        parameters=[moveit_config.robot_description,
                    moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics,
                    moveit_config.planning_pipelines,
                    moveit_config.joint_limits])

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        move_group, servo, rviz,
    ])
