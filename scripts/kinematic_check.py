#!/usr/bin/env python3
"""Deterministic velocity-response loss. No ROS, Gazebo, grasp, or contact dynamics."""
import argparse
import csv
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/coop_carry_bringup"))
from coop_carry_bringup.cooperative_control import Formation


def run(mode, response, directory):
    q = np.array([[-0.55, 0.0, 0.0], [0.55, 0.0, np.pi]])
    control = Formation(q, [0.0, 2.0, 0.0], 10.0, 0.4)
    dt = 0.02
    rows = []
    for i in range(601):
        t = i * dt
        k = response if 4 <= t < 5 else 1.0
        log = control.step(q, t, dt, mode)
        err = np.linalg.norm(log["er"][:2])
        rows.append(
            [t, k, *q.ravel(), 1000 * err, 1000 * np.linalg.norm(log["ec"][:2])]
        )
        u = log["cmd"].copy()
        u[1] *= k
        q += u * dt
    with (directory / f"{mode}_{response}.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "time",
                "robot2_response",
                "x1",
                "y1",
                "yaw1",
                "x2",
                "y2",
                "yaw2",
                "relative_mm",
                "center_mm",
            ]
        )
        w.writerows(rows)
    error = np.array(rows)[:501, -2]
    return [
        mode,
        response,
        np.sqrt(np.mean(error**2)),
        error.max(),
        error[-1],
        rows[-1][-2],
    ]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / "comparison.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "mode",
                "response_4_to_5s",
                "relative_rmse_mm",
                "peak_mm",
                "at_10s_mm",
                "at_12s_mm",
            ]
        )
        for response in [1.0, 0.95, 0.9, 0.8]:
            for mode in ["open_loop", "tangent", "closed_loop"]:
                w.writerow(run(mode, response, args.output))
