"""Closed-loop simulation: the IBVS law must centre the target and reach the grasp depth."""
import numpy as np

from arm_ibvs.ibvs import ibvs_joint_velocity
from arm_ibvs.kinematics import Chain, project

URDF = """
<robot name="t">
  <link name="base_link"/><link name="l1"/><link name="l2"/><link name="l3"/>
  <link name="l4"/><link name="l5"/><link name="cam"/><link name="opt"/>
  <joint name="joint1" type="revolute"><parent link="base_link"/><child link="l1"/>
    <origin xyz="0 0 0.07"/><axis xyz="0 0 1"/></joint>
  <joint name="joint2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0 0 0.03"/><axis xyz="0 1 0"/></joint>
  <joint name="joint3" type="revolute"><parent link="l2"/><child link="l3"/>
    <origin xyz="0 0 0.12"/><axis xyz="0 1 0"/></joint>
  <joint name="joint4" type="revolute"><parent link="l3"/><child link="l4"/>
    <origin xyz="0 0 0.12"/><axis xyz="0 1 0"/></joint>
  <joint name="joint5" type="revolute"><parent link="l4"/><child link="l5"/>
    <origin xyz="0 0 0.05"/><axis xyz="0 0 1"/></joint>
  <joint name="camj" type="fixed"><parent link="l5"/><child link="cam"/>
    <origin xyz="0.04 0 0.02" rpy="0 -1.5707963 0"/></joint>
  <joint name="optj" type="fixed"><parent link="cam"/><child link="opt"/>
    <origin rpy="-1.5707963 0 -1.5707963"/></joint>
</robot>
"""
NAMES = ["joint1", "joint2", "joint3", "joint4"]  # joint5 locked


def _features(chain, q, p_world):
    t = chain.fk(q)
    p_cam = t[:3, :3].T @ (p_world - t[:3, 3])
    xy = project(p_cam)
    return np.array([xy[0], xy[1], p_cam[2]])


def test_optical_axis_is_tool_z():
    chain = Chain(URDF, "base_link", "opt")
    t = chain.fk({})
    # arm straight up: camera looks up (+z of base)
    assert np.allclose(t[:3, 2], [0, 0, 1], atol=1e-6)


def test_jacobian_matches_finite_motion():
    chain = Chain(URDF, "base_link", "opt")
    q = {"joint1": 0.2, "joint2": 0.4, "joint3": 0.7, "joint4": 1.0}
    j = chain.jacobian(q, NAMES, frame="base")
    dq = np.array([0.001, -0.002, 0.001, 0.0005])
    q2 = {n: q[n] + d for n, d in zip(NAMES, dq)}
    dp = chain.fk(q2)[:3, 3] - chain.fk(q)[:3, 3]
    assert np.allclose(j[:3] @ dq, dp, atol=1e-5)


def test_ibvs_converges():
    chain = Chain(URDF, "base_link", "opt")
    q = {"joint1": 0.0, "joint2": 0.35, "joint3": 0.9, "joint4": 1.2, "joint5": 0.0}
    t = chain.fk(q)
    # object on the table, offset from where the camera points
    ray = t[:3, 2]
    s = (0.0 - t[2, 3]) / ray[2]
    p_world = t[:3, 3] + s * ray + np.array([0.04, 0.05, 0.0])
    p_world[2] = 0.0

    s_star = np.array([0.0, 0.0, 0.08])
    dt = 0.03
    e = None
    for _ in range(600):
        feat = _features(chain, q, p_world)
        jc = chain.jacobian(q, NAMES, frame="tip")
        qd, e = ibvs_joint_velocity(feat, s_star, jc, gain=1.0, max_vel=1.0)
        for n, v in zip(NAMES, qd):
            q[n] += v * dt
    assert abs(e[0]) < 0.01 and abs(e[1]) < 0.01, e
    assert abs(e[2]) < 0.005, e


def test_slow_base_slows_all_joints():
    """No joint faster than its own servo can, and the object still moves straight to the aim."""
    chain = Chain(URDF, "base_link", "opt")
    q = {"joint1": 0.0, "joint2": 0.35, "joint3": 0.9, "joint4": 1.2, "joint5": 0.0}
    jc = chain.jacobian(q, NAMES, frame="tip")
    s, goal = np.array([0.4, 0.3, 0.2]), np.array([0.0, 0.0, 0.2])
    free, _ = ibvs_joint_velocity(s, goal, jc, gain=3.0, max_vel=100.0)
    top = np.array([0.25, 0.7, 0.7, 0.7])
    qd, _ = ibvs_joint_velocity(s, goal, jc, gain=3.0, max_vel=top)
    assert np.all(np.abs(qd) <= top + 1e-9) and np.isclose(np.max(np.abs(qd) / top), 1.0)
    assert np.allclose(qd / np.linalg.norm(qd), free / np.linalg.norm(free))


def test_joint_at_limit_is_left_out():
    from arm_ibvs.ibvs import avoid_limits

    def solve(mask):          # pretend every usable joint wants +0.3 rad/s
        return np.where(mask, 0.3, 0.0)

    qd = avoid_limits(solve, 3, q=[0.0, 1.19, 0.0], lower=[-1, -1, -1], upper=[1.22, 1.22, 1.22])
    assert qd[1] == 0.0 and qd[0] > 0 and qd[2] > 0
    # moving away from the limit is allowed
    qd = avoid_limits(lambda m: np.where(m, -0.3, 0.0), 3, [0, 1.19, 0], [-1] * 3, [1.22] * 3)
    assert qd[1] < 0


def test_line_and_timing():
    from arm_ibvs.planner import plan_line, time_path
    chain = Chain(URDF.replace("joint4", "jointX").replace("joint5", "joint4").replace("jointX", "joint5"),
                  "base_link", "l5")
    q = {"joint1": 0.0, "joint2": 0.35, "joint3": 0.9, "joint4": 0.0, "joint5": 1.2}
    names = ["joint1", "joint2", "joint3", "joint5"]
    t0 = chain.fk(q)
    path, done = plan_line(chain, q, names, t0[:3, 2], 0.05, {})
    t1 = chain.fk(path[-1])
    assert abs(done - 0.05) < 1e-9
    assert np.linalg.norm(t1[:3, 3] - t0[:3, 3] - 0.05 * t0[:3, 2]) < 0.001
    assert t1[:3, 2] @ t0[:3, 2] > np.cos(np.radians(2))
    pts = time_path(path, names, done, 0.04, 0.4)
    assert np.allclose(pts[-1][1], [path[-1][n] for n in names])
    assert np.allclose(pts[-1][2], 0.0)
    assert max(abs(v) for p in pts for v in p[2]) <= 0.41


def test_image_axis_to_table_direction():
    from arm_ibvs.ibvs import ground_axis, mean_axis
    # camera 30 cm up looking straight down, image right = -y of the base, image down = -x
    cam = np.eye(4)
    cam[:3, :3] = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], dtype=float)
    cam[:3, 3] = [0.25, 0, 0.3]
    assert abs(abs(ground_axis(cam, 0, 0, 0.0, 0.0)) - np.pi / 2) < 1e-6      # horizontal in the image
    assert abs(np.sin(ground_axis(cam, 0, 0, np.pi / 2, 0.0))) < 1e-6         # vertical = radial
    a, agree = mean_axis([np.pi / 2 - 0.1, -np.pi / 2 + 0.1])                 # same line, two signs
    assert abs(abs(a) - np.pi / 2) < 1e-6 and agree > 0.95


def test_object_table():
    import pytest
    from arm_ibvs.ibvs import parse_objects
    t = parse_objects(["bottle height=0.02 size=0.08 grip=57", "sports ball height=0.03", ""])
    assert t == {"bottle": {"height": 0.02, "size": 0.08, "grip": 57.0}, "sports ball": {"height": 0.03}}
    with pytest.raises(ValueError):
        parse_objects(["orange hieght=0.03"])
