"""Planar two-base velocity control. Rows = robot1, robot2. All poses in world, SI."""

from dataclasses import dataclass
import math
import numpy as np

from .base_sequence import profile_speed


def wrap(x):
    return np.arctan2(np.sin(x), np.cos(x))


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def normal(p):
    return np.array([-p[1], p[0]])


def relative(q):
    xy = rotation(q[0, 2]).T @ (q[1, :2] - q[0, :2])
    return np.r_[xy, wrap(q[1, 2] - q[0, 2])]


def scale_for(u, linear, angular):
    speed = np.linalg.norm(u[:, :2], axis=1).max()
    return 1 / max(1.0, speed / linear, abs(u[:, 2]).max() / angular)


@dataclass(frozen=True)
class Gains:
    center_gain: float = 1.0
    relative_gain: float = 1.0
    center_yaw_gain: float = 1.0
    relative_yaw_gain: float = 1.0
    max_yaw_rate: float = 0.35
    max_acceleration: float = 0.5
    max_yaw_acceleration: float = 0.5
    position_tolerance: float = 0.01
    yaw_tolerance: float = 0.01745
    relative_tolerance: float = 0.01
    relative_yaw_tolerance: float = 0.01745
    correction_timeout: float = 8.0
    max_pair_age: float = 0.12
    direction_limit: float = 0.065

    def __post_init__(self):
        if not all(math.isfinite(x) and x > 0 for x in vars(self).values()):
            raise ValueError("All gains and limits must be finite and positive")
        if self.direction_limit >= math.pi / 2:
            raise ValueError("direction_limit must be less than pi/2")


class Formation:
    def __init__(self, origins, displacement, duration, vmax, gains=Gains()):
        self.q0 = np.array(origins, dtype=float)
        self.delta = np.array(displacement, dtype=float)
        if (
            self.q0.shape != (2, 3)
            or self.delta.shape != (3,)
            or not np.isfinite(np.r_[self.q0.ravel(), self.delta, duration, vmax]).all()
        ):
            raise ValueError(
                "Expected two planar poses and a finite world displacement"
            )
        self.delta[2] = wrap(self.delta[2])
        self.center0 = self.q0[:, :2].mean(axis=0)
        self.r0 = relative(self.q0)
        self.duration, self.vmax, self.g = duration, vmax, gains
        radius = np.linalg.norm(self.r0[:2]) / 2
        if (
            radius < 1e-4
            or duration <= 0
            or vmax <= 0
            or np.linalg.norm(self.delta) < 1e-8
        ):
            raise ValueError("Invalid formation or empty motion")
        peak = 1.875 / duration
        if (
            peak * (np.linalg.norm(self.delta[:2]) + radius * abs(self.delta[2]))
            > vmax + 1e-10
            or peak * abs(self.delta[2]) > gains.max_yaw_rate
        ):
            raise ValueError("Quintic speed bound exceeded, increase duration")
        self.previous = np.zeros_like(self.q0)

    def initial_twist(self, speed):
        # Path tangent at s=0. The velocity itself is zero at t=0.
        twist = np.tile(self.delta, (2, 1))
        for i in range(2):
            twist[i, :2] += self.delta[2] * normal(self.q0[i, :2] - self.center0)
        twist *= speed / np.linalg.norm(twist[:, :2], axis=1).max()
        return twist * scale_for(twist, self.vmax, self.g.max_yaw_rate)

    def reference(self, t):
        tau = min(1.0, max(0.0, t / self.duration))
        s = tau**3 * (10 - 15 * tau + 6 * tau**2)
        sd = profile_speed(t, self.duration, 1.0)
        center = np.r_[self.center0, 0.0] + s * self.delta
        offsets = (self.q0[:, :2] - self.center0) @ rotation(center[2]).T
        goal = self.q0.copy()
        goal[:, :2] = center[:2] + offsets
        goal[:, 2] = wrap(self.q0[:, 2] + center[2])
        ff = np.tile(sd * self.delta, (2, 1))
        for i in range(2):
            ff[i, :2] += ff[i, 2] * normal(offsets[i])
        return center, goal, ff

    def errors(self, q, center):
        angles = q[:, 2] - self.q0[:, 2]
        mean = np.exp(1j * angles).mean()
        if abs(mean) < 1e-5:
            raise ValueError("Ambiguous common heading")
        actual = np.r_[q[:, :2].mean(axis=0), np.angle(mean)]
        ec = center - actual
        ec[2] = wrap(ec[2])
        er = relative(q) - self.r0
        er[2] = wrap(er[2])
        return actual, ec, er

    def reached(self, q):
        center, goal, _ = self.reference(self.duration)
        _, _, er = self.errors(q, center)
        return bool(
            np.linalg.norm(goal[:, :2] - q[:, :2], axis=1).max()
            <= self.g.position_tolerance
            and abs(wrap(goal[:, 2] - q[:, 2])).max() <= self.g.yaw_tolerance
            and np.linalg.norm(er[:2]) <= self.g.relative_tolerance
            and abs(er[2]) <= self.g.relative_yaw_tolerance
        )

    def feedback(self, q, t, ec, er):
        # p12 is expressed in robot 1. Its derivative uses omega1, not omega_center.
        center = profile_speed(t, self.duration, 1.0) * self.delta
        vc = center[:2] + self.g.center_gain * ec[:2]
        wc = center[2] + self.g.center_yaw_gain * ec[2]
        dw = self.g.relative_yaw_gain * er[2]
        w1, w2 = wc + dw / 2, wc - dw / 2
        dv = rotation(q[0, 2]) @ (
            w1 * normal(self.r0[:2] + er[:2]) - self.g.relative_gain * er[:2]
        )
        return np.array([np.r_[vc - dv / 2, w1], np.r_[vc + dv / 2, w2]])

    def step(self, q, t, dt, mode, floor=0.0, hold=False):
        if (
            not np.isfinite(q).all()
            or not math.isfinite(t)
            or not 0 < dt <= self.g.max_pair_age
        ):
            raise ValueError("Invalid pose or odometry interval")
        center, goal, ff = self.reference(t)
        actual, ec, er = self.errors(q, center)
        u = ff.copy()
        if mode == "closed_loop":
            u = self.feedback(q, t, ec, er)
        elif mode == "tangent":
            if self.delta[2] != 0:
                raise ValueError("Tangent baseline only supports translation")
            axis = self.delta[:2] / np.linalg.norm(self.delta[:2])
            along = (goal[:, :2] - q[:, :2]) @ axis
            u[:, :2] += (self.g.center_gain * along)[:, None] * axis
        elif mode != "open_loop":
            raise ValueError("Unknown controller")
        fb = u - ff
        # Like the original start_floor, prevent a return to the stationary steering gate.
        # Bound steering changes during straight travel. Release for final XY correction.
        if t < self.duration and self.delta[2] == 0:
            axis = self.delta[:2] / np.linalg.norm(self.delta[:2])
            side = normal(axis)
            for row in u:
                forward = max(floor if t < self.duration / 2 else 0.0, row[:2] @ axis)
                lateral = forward * math.tan(self.g.direction_limit)
                row[:2] = (
                    forward * axis + np.clip(row[:2] @ side, -lateral, lateral) * side
                )
        if hold or (mode != "closed_loop" and t >= self.duration):
            u.fill(0.0)
        scale = scale_for(u, self.vmax, self.g.max_yaw_rate)
        change = scale * u - self.previous
        rate = scale_for(
            change, dt * self.g.max_acceleration, dt * self.g.max_yaw_acceleration
        )
        self.previous = self.previous + rate * change
        return dict(
            center_ref=center,
            center=actual,
            ec=ec,
            er=er,
            goal=goal,
            ff=ff,
            fb=fb,
            cmd=self.previous.copy(),
            scale=scale,
            rate=rate,
        )
