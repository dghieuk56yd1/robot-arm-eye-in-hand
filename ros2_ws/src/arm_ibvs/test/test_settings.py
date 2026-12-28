"""What stands in ibvs.yaml must not be able to lead the arm astray."""
from pathlib import Path

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")

SETTINGS = Path(__file__).resolve().parent.parent / "config/ibvs.yaml"


def model_of_the_base(speed, accel):
    """deg/s and deg/s^2 the program expects of the base with these numbers in ibvs.yaml"""
    from arm_ibvs.ibvs_node import IbvsNode
    rest = "60.0, 90.0, 120.0, 120.0]", "240.0, 240.0, 240.0, 240.0]"
    rclpy.init(args=["--ros-args", "--params-file", str(SETTINGS), "-p", f"servo_speed:=[{speed}, {rest[0]}",
                     "-p", f"servo_accel:=[{accel}, {rest[1]}"])
    try:
        node = IbvsNode()
        out = np.degrees([node.servos.max_speed[0], node.servos.max_accel[0]])
        assert np.degrees(node.max_vel[0]) <= out[0] + 1e-6 and np.degrees(node.jog_acc[0]) <= out[1] + 1e-6
        node.destroy_node()
        return out
    finally:
        rclpy.shutdown()


def test_a_measured_speed_is_used():
    assert np.allclose(model_of_the_base(30.0, 50.0), [27.0, 45.0])


def test_an_impossible_speed_is_not():
    assert np.allclose(model_of_the_base(5.4, 5.0), [14.4, 22.5])
