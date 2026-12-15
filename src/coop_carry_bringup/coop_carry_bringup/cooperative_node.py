"""Opt-in formation control. Reuse the existing simulation lock, ROS services and watchdogs."""

import csv
from dataclasses import asdict
import math
from pathlib import Path
import time

import numpy as np

from .base_interface import ROBOTS, world_to_body
from .base_move_node import BaseMoveNode, run_base_node
from .cooperative_control import Formation, Gains, wrap


def paired(history):
    second = {s.stamp: s for s in history["robot2"]}
    for first in reversed(history["robot1"]):
        if first.stamp in second:
            return first, second[first.stamp]
    return None


class CooperativeNode(BaseMoveNode):
    supports_rotation = True

    def __init__(self):
        super().__init__()
        if self.mode == "mock":
            # Same facing pair as config/robots.yaml. The legacy mock starts at (0, 0) twice.
            first, second = self.interface.states.values()
            first.x, second.x, second.yaw = -0.55, 0.55, math.pi
        if not all(
            math.isfinite(v) and v > 0
            for v in (
                self.align_timeout,
                self.align_speed,
                self.align_hold,
                self.align_tol,
            )
        ):
            raise ValueError("Invalid steering preparation parameters")
        if self.align_speed > self.settings.max_speed:
            raise ValueError("align_speed exceeds max_speed")

    def configure_trajectory(self):
        self.control_mode = self.declare_parameter("control_mode", "closed_loop").value
        if self.control_mode not in ("open_loop", "tangent", "closed_loop"):
            raise ValueError("Unknown control_mode")
        self.gains = Gains(
            **{
                k: self.declare_parameter(k, v).value
                for k, v in asdict(Gains()).items()
            }
        )
        self.trace_path = self.declare_parameter("trace_path", "").value
        self.absolute = self.declare_parameter("absolute_center", False).value
        self.goal_xy = np.array(
            [self.declare_parameter(name, 0.0).value for name in ("goal_x", "goal_y")]
        )
        self.trace = None
        self.plan = None
        self.last_pair = None
        self.last_clock = 0.0
        self.index = 0
        self.goal_ok = False
        self.closed = self.control_mode == "closed_loop"
        if self.control_mode == "tangent" and self.settings.target_yaw_delta:
            raise ValueError("Use open_loop as the rotation baseline")

    def sample(self):
        now = self.sim_time()
        if self.mode == "mock":
            return now, list(self.interface.states.values())
        states = paired(self.interface.history)
        if (
            states is None
            or not -0.1 <= now - states[0].stamp <= self.gains.max_pair_age
        ):
            raise ValueError("No fresh synchronized odometry pair")
        return states[0].stamp, states

    @staticmethod
    def poses(states):
        return np.array([[st.x, st.y, st.yaw] for st in states])

    def start(self, request, response):
        if self.aligning is not None or self.sequence.state != "ARMED":
            response.success, response.message = False, "Not armed or already aligning"
            return response
        try:
            stamp, states = self.sample()
            s = self.settings
            displacement = (
                s.distance
                * np.array([s.direction_x, s.direction_y])
                / math.hypot(s.direction_x, s.direction_y)
            )
            if self.absolute:
                displacement = self.goal_xy - self.poses(states)[:, :2].mean(axis=0)
            plan = Formation(
                self.poses(states),
                [*displacement, s.target_yaw_delta],
                s.duration,
                s.max_speed,
                self.gains,
            )
        except ValueError as ex:
            response.success, response.message = False, str(ex)
            return response
        super().start(request, response)
        if response.success:
            self.plan = plan
            self.goal_ok = False
            self.last_pair = stamp
            self.last_clock = self.sim_time()
            self.clock_wall = time.monotonic()
            self.aligned_since = None
            self.initial_yaws = dict(zip(ROBOTS, map(float, plan.q0[:, 2])))
            self.initial_positions = dict(zip(ROBOTS, plan.q0[:, :2]))
            self.index += 1
            if self.trace_path:
                path = Path(self.trace_path)
                if self.index > 1:
                    path = path.with_name(f"{path.stem}-{self.index}{path.suffix}")
                try:
                    self.trace = path.open("x", buffering=1)
                    self.writer = None
                except OSError as ex:
                    self.fail(str(ex))
                    response.success, response.message = False, str(ex)
        return response

    def reset(self, request, response):
        response = super().reset(request, response)
        if response.success:
            self.plan = None
            self.max_lag = 0.0
            self.goal_ok = False
        return response

    def fail(self, reason):
        self.aligning = self.aligned_since = None
        self.sequence.fail(reason)
        self.interface.stop()

    def align_pair(self, t, q):
        # Use each module's actual direction, including rotation about the midpoint.
        twist = self.plan.initial_twist(self.align_speed)
        yaw = dict(zip(ROBOTS, q[:, 2]))
        self.interface.command_twists(twist, yaw)
        error = 0.0
        if self.mode != "mock":
            for robot, (vx, vy, w) in zip(ROBOTS, twist):
                x, y = world_to_body(vx, vy, yaw[robot])
                steer = self.interface.states[robot].steer
                if len(steer) != 3:
                    raise ValueError("Missing steering angles")
                for a, dx, dy in zip(
                    steer, (0.1371, 0.1371, -0.2899), (0.2554, -0.2554, 0.0)
                ):
                    target = math.atan2(y + w * dx, x - w * dy)
                    error = max(
                        error, abs((a - target + math.pi / 2) % math.pi - math.pi / 2)
                    )
        self.align_error = error
        if error >= self.align_tol:
            self.aligned_since = None
        elif self.aligned_since is None:
            self.aligned_since = t
        elif t - self.aligned_since >= self.align_hold:
            self.aligning = None
            self.sequence.start(t, time.monotonic())
            self.plan.previous = twist.copy()
        return twist

    def record(self, t, q, states, data):
        if not self.trace:
            return
        state = "ALIGNING" if self.aligning is not None else self.sequence.state
        row = dict(
            sim=t,
            elapsed=t - self.sequence.started_sim if state != "ALIGNING" else -1.0,
            state=state,
            mode=self.control_mode,
            at_goal=int(self.goal_ok),
            wall=time.time(),
        )
        data.update(
            q=q, q0=self.plan.q0, vel=np.array([[s.vx, s.vy, s.wz] for s in states])
        )
        for key, value in data.items():
            if np.ndim(value) == 0:
                row[key] = value
            else:
                for i, x in enumerate(np.ravel(value)):
                    row[f"{key}{i}"] = x
        if self.writer is None:
            self.writer = csv.DictWriter(self.trace, fieldnames=list(row))
            self.writer.writeheader()
        self.writer.writerow(row)

    def control_tick(self, wall):
        ready, reason = self.ready()
        if not ready:
            raise ValueError(reason)
        now = self.sim_time()
        if now < self.last_clock - 1e-6:
            raise ValueError("Simulation clock reversed")
        if now > self.last_clock:
            self.last_clock, self.clock_wall = now, wall
        if wall - self.clock_wall > self.settings.clock_timeout:
            raise ValueError("Simulation clock stopped")
        t, states = self.sample()
        dt = t - self.last_pair
        if dt <= 0:
            return
        self.last_pair = t
        q = self.poses(states)
        if self.aligning is not None:
            if t - self.aligning > self.align_timeout:
                raise ValueError("Steering alignment timeout")
            twist = self.align_pair(t, q)
            center, goal, ff = self.plan.reference(0.0)
            actual, ec, er = self.plan.errors(q, center)
            data = dict(
                center_ref=center,
                center=actual,
                ec=ec,
                er=er,
                goal=goal,
                ff=ff,
                fb=ff,
                cmd=twist,
                scale=1.0,
                rate=1.0,
            )
        else:
            self.goal_ok = self.plan.reached(q)
            s = self.sequence
            elapsed = t - s.started_sim
            if self.settings.target_yaw_delta:
                # Individual bases may pivot about different radii.
                moved = (
                    abs(wrap(q[0, 2] - self.plan.q0[0, 2])) > 1.0e-4
                    and abs(wrap(q[1, 2] - self.plan.q0[1, 2])) > 1.0e-4
                )
            else:
                distance = np.linalg.norm(self.plan.delta[:2])
                travel = (q[:, :2] - self.plan.q0[:, :2]) @ (
                    self.plan.delta[:2] / distance
                )
                moved = bool(
                    np.min(travel) >= min(self.settings.min_travel, 0.1 * distance)
                )
            s.tick(
                t,
                wall,
                True,
                self.stopped(),
                moved,
                reached=self.goal_ok,
                correction_timeout=(
                    self.gains.correction_timeout if self.closed else None
                ),
                use_sim_settle=True,
            )
            if s.state == "FAULT":
                raise ValueError(s.reason)
            data = self.plan.step(
                q,
                elapsed,
                dt,
                self.control_mode,
                floor=self.align_speed if self.start_floor else 0.0,
                hold=s.state != "MOVING",
            )
            self.max_lag = float(
                max(
                    self.max_lag,
                    np.linalg.norm(data["goal"][:, :2] - q[:, :2], axis=1).max(),
                )
            )
            if s.state == "DONE":
                self.interface.stop()
                data["cmd"].fill(0.0)
            else:
                # Feedforward-only rotation uses planned heading, without pose feedback.
                yaws = dict(zip(ROBOTS, q[:, 2] if self.closed else data["goal"][:, 2]))
                self.interface.command_twists(data["cmd"], yaws)
        self.record(t, q, states, data)

    def tick(self):
        wall = time.monotonic()
        try:
            self.interface.update(min(wall - self.last_tick, 0.1))
            self.last_tick = wall
            if self.aligning is not None or self.sequence.state in self.sequence.ACTIVE:
                self.control_tick(wall)
            else:
                self.interface.stop()
        except Exception as exc:
            self.fail(str(exc))
        if (
            self.trace
            and self.aligning is None
            and self.sequence.state not in self.sequence.ACTIVE
        ):
            self.trace.close()
            self.trace = None
        self.report()

    def snapshot(self):
        status = super().snapshot()
        status.update(
            control_mode=self.control_mode,
            at_goal=self.goal_ok,
            aligning=self.aligning is not None,
        )
        if self.aligning is not None or self.sequence.state not in (
            "MOVING",
            "STOPPING",
            "DONE",
        ):
            status["elapsed"] = 0.0
        if self.plan is not None and self.initial_positions:
            _, goal, _ = self.plan.reference(self.settings.duration)
            for i, name in enumerate(ROBOTS):
                entry = status["robots"][name]
                error = goal[i, :2] - [entry["x"], entry["y"]]
                entry.update(
                    target_x=float(goal[i, 0]),
                    target_y=float(goal[i, 1]),
                    target_yaw=float(goal[i, 2]),
                    target_error=float(np.linalg.norm(error)),
                    yaw_error=float(wrap(goal[i, 2] - entry["yaw"])),
                )
        return status


def main():
    run_base_node(CooperativeNode)
