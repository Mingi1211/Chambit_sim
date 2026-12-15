"""ROS messages without starting a ROS graph."""

from types import SimpleNamespace
import math
import numpy as np
import pytest
from coop_carry_bringup.base_interface import (
    SwerveBaseInterface,
    MockBaseInterface,
    ROBOTS,
    BaseFeedback,
)
from coop_carry_bringup.base_sequence import BaseSequence, MoveSettings
from coop_carry_bringup.cooperative_node import CooperativeNode, paired


def test_signed_angular_velocity_and_current_heading():
    out = []
    node = SimpleNamespace(
        publishers={r: SimpleNamespace(publish=out.append) for r in ROBOTS}
    )
    SwerveBaseInterface.command_twists(
        node,
        np.array([[0.0, 1.0, -0.05], [0.0, 1.0, 0.03]]),
        dict(zip(ROBOTS, [math.pi / 2, -math.pi / 2])),
    )
    assert [m.linear.x for m in out] == pytest.approx([1.0, -1.0])
    assert [m.angular.z for m in out] == pytest.approx([-0.05, 0.03])


def test_latest_common_sim_stamp():
    history = {
        "robot1": [BaseFeedback(stamp=s) for s in [1.0, 1.02]],
        "robot2": [BaseFeedback(stamp=s) for s in [1.0, 1.04]],
    }
    assert paired(history)[0].stamp == 1.0
    history["robot2"].pop(0)
    assert paired(history) is None


@pytest.mark.parametrize("fault", ["lost", "stale", "clock", "ownership", "backwards"])
def test_both_stop_on_fault(fault):
    settings = MoveSettings()
    interface = MockBaseInterface(None, settings)
    interface.command_twists([[0.1, 0.2, 0.3], [0.1, 0.2, -0.3]], {})
    interface.history = {r: [] for r in ROBOTS}
    if fault == "stale":
        interface.history = {r: [BaseFeedback(stamp=1.0)] for r in ROBOTS}
    sequence = BaseSequence(settings)
    sequence.on_lift(True)
    sequence.start(1.0, 1.0)
    node = SimpleNamespace(
        sequence=sequence,
        interface=interface,
        mode="swerve",
        aligning=None,
        last_clock=2.0,
        sim_time=lambda: 1.0 if fault == "backwards" else 2.0,
        last_tick=0.0,
        settings=settings,
        trace=None,
        report=lambda: None,
        gains=SimpleNamespace(max_pair_age=0.12),
        clock_wall=0.0 if fault == "clock" else math.inf,
        ready=lambda: (fault != "ownership", "lost ownership"),
    )
    node.sample = lambda: CooperativeNode.sample(node)
    node.control_tick = lambda wall: CooperativeNode.control_tick(node, wall)
    node.fail = lambda why: CooperativeNode.fail(node, why)
    CooperativeNode.tick(node)
    assert sequence.state == "FAULT"
    assert all(v == (0.0, 0.0) for v in interface.velocities.values())
    assert not any(interface.rates.values())
    assert any(s in sequence.reason.lower() for s in ["ownership", "odometry", "clock"])


def test_stop_during_alignment_clears_latch():
    node = SimpleNamespace(
        aligning=1.0,
        aligned_since=0.5,
        interface=MockBaseInterface(None, MoveSettings()),
        sequence=BaseSequence(MoveSettings()),
        report=lambda: None,
    )
    node.sequence.on_lift(True)
    CooperativeNode.abort(node, None, SimpleNamespace())
    assert node.sequence.state == "FAULT" and node.aligning is None
