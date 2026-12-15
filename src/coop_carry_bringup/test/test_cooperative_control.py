"""Pure math and sequence tests. No ROS graph or Gazebo required."""

import math
import numpy as np
import pytest

from coop_carry_bringup.base_sequence import MoveSettings, BaseSequence
from coop_carry_bringup.cooperative_control import (
    Formation,
    Gains,
    relative,
    rotation,
    wrap,
    scale_for,
)

START = np.array([[-0.55, 0.0, 0.0], [0.55, 0.0, math.pi]])


def plan(angle=0.0):
    return Formation(START, [0.0, 2.0 if not angle else 0.0, angle], 10.0, 0.4)


@pytest.mark.parametrize("angle", [0.0, math.pi / 2, -1.1, math.pi])
def test_rigid_transform(angle):
    q = START.copy()
    q[:, :2] = q[:, :2] @ rotation(angle).T + [2, 4]
    q[:, 2] = wrap(q[:, 2] + angle)
    er = relative(q) - relative(START)
    er[2] = wrap(er[2])
    assert np.linalg.norm(er) < 1e-12
    assert abs(plan().errors(q, np.array([2.0, 4.0, angle]))[1][2]) < 1e-12


@pytest.mark.parametrize("angle", [0.0, 0.5, -0.5])
def test_trajectory(angle):
    form = plan(angle)
    for t in [-1.0, 0.0, 10.0, 11.0]:
        _, q, ff = form.reference(t)
        assert np.allclose(ff, 0)
        assert form.reached(q) == (t >= 10.0)
    for t in np.linspace(0.1, 9.9, 30):
        center, q, ff = form.reference(t)
        actual, ec, er = form.errors(q, center)
        assert np.allclose(center, actual)
        assert np.allclose(form.feedback(q, t, ec, er), ff)
        dp = form.reference(t + 1e-5)[1] - form.reference(t - 1e-5)[1]
        dp[:, 2] = wrap(dp[:, 2])
        assert np.allclose(dp / 2e-5, ff, atol=1e-8)


def test_error_derivatives_with_nonzero_rotation_and_offsets():
    form = plan(0.7)
    center, q, _ = form.reference(5.0)
    q[0] += [0.04, -0.03, 0.2]
    q[1] += [-0.02, 0.01, -0.1]
    _, ec, er = form.errors(q, center)
    u = form.feedback(q, 5.0, ec, er)
    dt = 1e-6
    _, ec2, er2 = form.errors(q + dt * u, form.reference(5.0 + dt)[0])
    assert np.allclose((ec2 - ec) / dt, -ec, atol=1e-6)
    assert np.allclose((er2 - er) / dt, -er, atol=1e-6)


@pytest.mark.parametrize("angle", [0.0, 0.3])
def test_closed_loop_with_disturbance(angle):
    form = plan(angle)
    q = START.copy()
    for i in range(650):
        if i == 180:
            q[1] += [0.025, 0.04, 0.02]
        u = form.step(q, i * 0.02, 0.02, "closed_loop")["cmd"]
        q += 0.02 * u
    assert form.reached(q)


def test_limits_and_rate():
    u = np.array([[0.5, 0.0, 0.0], [0.3, 0.0, 0.1]])
    assert scale_for(u, 0.4, 1.0) == pytest.approx(0.8)
    assert scale_for(u, 0.4, 0.05) == pytest.approx(0.5)
    form = plan()
    prev = form.previous.copy()
    for t in np.arange(0.0, 12.0, 0.02):
        q = START.copy()
        q[1, 2] += 1
        cmd = form.step(q, t, 0.02, "closed_loop")["cmd"]
        assert np.max(np.linalg.norm(cmd[:, :2], axis=1)) <= 0.4000001
        assert np.max(abs(cmd[:, 2])) <= 0.3500001
        assert np.max(np.linalg.norm((cmd - prev)[:, :2], axis=1)) <= 0.01000001
        assert np.max(abs((cmd - prev)[:, 2])) <= 0.01000001
        prev = cmd


def test_invalid_data():
    with pytest.raises(ValueError):
        Gains(center_gain=float("nan"))
    with pytest.raises(ValueError):
        plan().step(START, 5.0, 0.5, "closed_loop")
    with pytest.raises(ValueError):
        plan().step(START * np.nan, 5.0, 0.02, "closed_loop")
    with pytest.raises(ValueError):
        Formation(START, [0.0, 2.0, 1.0], 10.0, 0.4)


def test_open_loop_does_not_track():
    a, b = plan(), plan()
    for t in np.arange(0.0, 11.0, 0.02):
        assert np.allclose(
            a.step(START, t, 0.02, "open_loop")["cmd"],
            b.step(START + 0.1, t, 0.02, "open_loop")["cmd"],
        )


def test_timeout_and_drift():
    seq = BaseSequence(MoveSettings())
    seq.on_lift(True)
    seq.start(0.0, 0.0)
    for t, ok, state in [
        (10.0, False, "MOVING"),
        (10.4, True, "STOPPING"),
        (10.6, False, "MOVING"),
        (18.1, False, "FAULT"),
    ]:
        seq.tick(
            t,
            t,
            True,
            True,
            True,
            reached=ok,
            correction_timeout=8.0,
            use_sim_settle=True,
        )
        assert seq.state == state
