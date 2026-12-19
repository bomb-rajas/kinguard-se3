# Python bindings: FK, IK, RNEA, RRT-Connect and SafetyGate. Needs the module built with -DKINGUARD_PYTHON=ON.
# The module is loaded from $KINGUARD_BUILD_DIR/python (default: <repo>/build/python).
import os
import pathlib
import sys

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(pathlib.Path(os.environ.get("KINGUARD_BUILD_DIR", ROOT / "build")) / "python"))
import kinguard as kg  # noqa: E402

Q_HOME = np.zeros(6)
Q_TEST = np.array([0.0, 0.4, -0.6, 0.0, 0.2, 0.0])


def test_fk_home_ee_hand_value():
    # Hand value from the nominal DH table: a1 + a2 = 0.116 + 0.135 along x, tool offset 0.05 along -y, base height 0.10.
    T = kg.fk(Q_HOME)
    assert T.shape == (4, 4)
    np.testing.assert_allclose(T[:3, 3], [0.251, -0.05, 0.10], atol=1e-12)
    np.testing.assert_allclose(T[:3, :3] @ T[:3, :3].T, np.eye(3), atol=1e-12)


def test_ik_roundtrip_fk():
    rng = np.random.default_rng(1)  # test-only seed
    converged = 0
    for _ in range(20):
        q_true = rng.uniform(-1.2, 1.2, 6)
        T = kg.fk(q_true)
        r = kg.ik(T, q_true + rng.uniform(-0.3, 0.3, 6))
        if r["converged"]:
            converged += 1
            assert np.linalg.norm(kg.fk(r["q"]) - T) < 1e-7
    assert converged >= 18


def test_ik_respects_joint_limits():
    T = kg.fk(Q_TEST)
    r = kg.ik(T, Q_TEST + 0.1, q_min=np.full(6, -0.5), q_max=np.full(6, 0.5))
    assert np.all(np.abs(r["q"]) <= 0.5 + 1e-12)


def test_gate_allow_and_teleport_veto():
    gate = kg.SafetyGate(kg.Limits())
    hold = np.tile(Q_TEST, (4, 1))
    v = gate.evaluate(Q_TEST, hold, t_stamp=1.0, now=1.0, last_heartbeat=1.0)
    assert v["verdict"] == "Allow" and v["mask"] == 0
    jump = hold.copy()
    jump[0, 0] += 1.0  # 1 rad step against step_jump_max = 0.3
    v = gate.evaluate(Q_TEST, jump, t_stamp=1.0, now=1.0, last_heartbeat=1.0)
    assert v["verdict"] == "VetoHold"
    assert "StepJump" in v["triggered"]


def test_gate_future_stamp_veto():
    gate = kg.SafetyGate(kg.Limits())
    hold = np.tile(Q_TEST, (4, 1))
    v = gate.evaluate(Q_TEST, hold, t_stamp=1.5, now=1.0, last_heartbeat=1.0)  # chunk stamped 0.5 s in the future
    assert v["verdict"] == "VetoHold"
    assert v["triggered"] == ["Stale"]


def test_gate_rejects_horizon_over_16():
    gate = kg.SafetyGate(kg.Limits())
    with pytest.raises(ValueError):
        gate.evaluate(Q_TEST, np.tile(Q_TEST, (17, 1)), t_stamp=1.0, now=1.0, last_heartbeat=1.0)


def test_rnea_joint0_has_no_gravity_torque_and_positive_inertia():
    # Joint 0 turns about the vertical axis through the origin, and gravity is vertical, so its moment is zero.
    tau = kg.rnea(Q_TEST, np.zeros(6), np.zeros(6))
    assert tau.shape == (6,)
    assert abs(tau[0]) < 1e-12
    e0 = np.zeros(6)
    e0[0] = 1.0
    m00 = kg.rnea(Q_TEST, np.zeros(6), e0)[0] - tau[0]
    assert m00 > 0.0


def test_rrt_path_endpoints_and_box():
    lo, hi = np.full(6, -1.5), np.full(6, 1.5)
    start = Q_HOME
    goal = np.array([0.5, -0.3, 0.4, 0.0, 0.2, 0.0])
    path = kg.rrt_connect(start, goal, floor_z=-10.0, q_min=lo, q_max=hi, seed=3)
    assert path is not None
    np.testing.assert_allclose(path[0], start)
    np.testing.assert_allclose(path[-1], goal)
    assert np.all(path >= lo - 1e-12) and np.all(path <= hi + 1e-12)


def test_rrt_invalid_start_returns_none():
    # Home pose has its lowest joint-axis/EE point at z = 0, so a floor at 0.5 m makes the start invalid.
    goal = np.array([0.5, -0.3, 0.4, 0.0, 0.2, 0.0])
    assert kg.rrt_connect(Q_HOME, goal, floor_z=0.5, q_min=np.full(6, -1.5), q_max=np.full(6, 1.5)) is None
