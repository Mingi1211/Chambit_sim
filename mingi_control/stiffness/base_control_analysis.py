#!/usr/bin/env python3
"""Compare Gazebo trials on a common simulation time grid; keep failed runs visible."""
import argparse
import csv
from pathlib import Path
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

COLORS = {"open_loop": "#d45e26", "closed_loop": "#0068b5", "tangent": "#30935e"}
NAMES = {
    "open_loop": "Open loop",
    "closed_loop": "Cooperative",
    "tangent": "Along track",
}
norm = lambda a: np.linalg.norm(a, axis=-1)
rms = lambda a: np.sqrt(np.mean(a**2))


def matrix(rows, key, n):
    return np.array([[float(row[f"{key}{i}"]) for i in range(n)] for row in rows])


def table(path, rows):
    if not rows:
        return
    with path.open("w") as f:
        writer = csv.DictWriter(
            f, fieldnames=list(dict.fromkeys(k for r in rows for k in r))
        )
        writer.writeheader()
        writer.writerows(rows)


def hands(folder, t0, grid, result):
    path = folder / "samples.csv"
    if not path.exists() or path.stat().st_size < 500:
        return
    a = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    # Each record contains four source wrench timestamps and both joint timestamps.
    good = (np.ptp(a[:, :6], axis=1) <= 0.02) & np.isfinite(a[:, :42]).all(axis=1)
    a = a[good]
    if not len(a):
        return
    t, indices = np.unique(a[:, 0] - t0, return_index=True)
    a = a[indices]
    xy = norm(a[:, 30:42].reshape(-1, 4, 3)[:, :, :2])
    before = (t >= -1.1) & (t <= grid[-1] + 0.02)
    t, xy, q = t[before], xy[before], a[before, 42:]
    if (
        len(t) < 2
        or t[0] > -0.98
        or t[-1] < grid[-1] - 0.025
        or np.diff(t).max() > 0.10
    ):
        result["force_data"] = "insufficient coverage"
        return
    result["force_data"] = "ok"
    i = (t >= 0) & (t <= grid[-1])
    result["raw_force_max_N"] = xy[i].max()
    result["raw_force_median_N"] = np.median(xy[i])
    result["pre_force_median_N"] = np.median(xy[(t >= -1.0) & (t < 0.0)])
    # Same trailing 1-s median per hand as final_check.py, including pre-roll.
    roll = np.array([np.median(xy[(t >= s - 1) & (t <= s)], axis=0) for s in grid])
    result["force_peak_N"] = roll.max()
    result["force_median_N"] = np.median(roll)
    result["above36_4_s"] = np.sum(roll[:-1].max(axis=1) > 36.4) * 0.02
    for j in range(4):
        result[f"hand{j+1}_peak_N"] = roll[:, j].max()
    if np.isfinite(q).all():
        qs = np.array([np.interp(grid, t, col) for col in q.T]).T
        result["arm_travel_rad"] = abs(np.diff(qs, axis=0)).sum()
    return roll


def analyze(folder, duration):
    mode, kind = (folder / "case.txt").read_text().split()
    r = dict(trial=folder.name, experiment=kind, mode=mode, done=False, at_goal=False)
    if kind == "carry":
        log = folder / "run.log"
        message = log.read_text() if log.exists() else ""
        r["placement"] = (
            "passed"
            if "— 성공" in message
            else "failed" if "확인 필요" in message else "incomplete"
        )
    file = folder / "control.csv"
    if not file.exists():
        return r, None
    with file.open() as stream:
        rows = [x for x in csv.DictReader(stream) if float(x["elapsed"]) >= 0]
    if not rows:
        return r, None
    last = rows[-1]
    t = np.array([float(x["elapsed"]) for x in rows])
    t0 = float(rows[0]["sim"]) - t[0]
    r.update(
        done=last["state"] == "DONE",
        at_goal=bool(int(last["at_goal"])),
        end_s=t[-1],
        n_samples=len(t),
    )
    if len(t) < 2 or t[-1] < duration - 1e-6 or np.diff(t).max() > 0.12 + 1e-6:
        return r, None
    grid = np.arange(0, duration + 1e-7, 0.02)

    def get(key, n):
        return np.column_stack(
            [np.interp(grid, t, col) for col in matrix(rows, key, n).T]
        )

    q = get("q", 6)
    goal = get("goal", 6)
    er = get("er", 3)
    ec = get("ec", 3)
    vel = get("vel", 6)
    speed = np.array([norm(vel[:, j : j + 2]) for j in (0, 3)]).T
    pos = norm(er[:, :2]) * 1000
    cen = norm(ec[:, :2]) * 1000
    end = matrix([last], "q", 6).reshape(2, 3) - matrix([last], "goal", 6).reshape(2, 3)
    accel = np.diff(vel[:, [0, 1, 3, 4]].reshape(-1, 2, 2), axis=0) / 0.02
    yaw = np.degrees(er[:, 2])
    post = t > duration + 1e-6
    hit = [
        float(x["elapsed"])
        for x in rows
        if int(x["at_goal"]) and float(x["elapsed"]) >= duration - 1e-6
    ]
    r.update(
        align_rel_mm=pos[0],
        moving_only_delta_rmse_mm=rms(norm(er[:, :2] - er[0, :2])) * 1000,
        dx_max_mm=abs(er[:, 0]).max() * 1000,
        dy_max_mm=abs(er[:, 1]).max() * 1000,
        rel_rmse_mm=rms(pos),
        rel_peak_mm=pos.max(),
        rel_yaw_rmse_deg=rms(yaw),
        rel_yaw_max_deg=abs(yaw).max(),
        center_rmse_mm=rms(cen),
        center_yaw_rmse_deg=rms(np.degrees(ec[:, 2])),
        base1_final_mm=norm(end[0, :2]) * 1000,
        base2_final_mm=norm(end[1, :2]) * 1000,
        base1_forward_m=q[-1, 1] - goal[0, 1],
        base2_forward_m=q[-1, 4] - goal[0, 4],
        angular_max_radps=abs(vel[:, [2, 5]]).max(),
        final_max_mm=norm(end[:, :2]).max() * 1000,
        final_max_deg=np.max(
            abs(np.degrees(np.arctan2(np.sin(end[:, 2]), np.cos(end[:, 2]))))
        ),
        final_rel_mm=norm(matrix([last], "er", 3)[0, :2]) * 1000,
        hit_s=hit[0] if hit else None,
        settle_s=t[-1] - duration if r["done"] and r["at_goal"] else None,
        post_rel_rmse_mm=(
            rms(norm(matrix(rows, "er", 3)[post, :2])) * 1000 if post.any() else None
        ),
        speed_max_mps=speed.max(),
        accel_rms=rms(norm(accel)),
        accel_max=norm(accel).max(),
        jerk_rms=rms(norm(np.diff(accel, axis=0) / 0.02)),
        limited_fraction=np.mean(
            [
                float(x["scale"]) < 1 or float(x["rate"]) < 1
                for x in rows
                if float(x["elapsed"]) <= duration
            ]
        ),
    )
    roll = None
    if kind == "carry":
        boxfile = folder / "run_box.csv"
        dropped = False
        if boxfile.exists() and boxfile.stat().st_size > 80:
            a = np.loadtxt(boxfile, delimiter=",", skiprows=1, ndmin=2)
            clock = [float(row["wall"]) for row in rows]
            bt = np.interp(a[:, 0], clock, t, left=-10.0, right=duration + 10)
            mask = (bt >= 0) & (bt <= duration)
            if mask.any():
                dropped = bool(a[mask, 3].min() < 0.5)
                # Box displacement relative to its own starting position. Slow gz model sampling.
                ref_xy = np.column_stack(
                    [
                        np.interp(bt[mask], grid, get("center_ref", 3)[:, j])
                        for j in (0, 1)
                    ]
                )
                ref_xy -= get("center_ref", 3)[0, :2]
                delta = a[mask, 1:3] - a[0, 1:3]
                r.update(
                    box_tracking_rmse_mm=rms(norm(delta - ref_xy)) * 1000,
                    box_final_error_mm=norm(
                        (a[-1, 1:3] - a[0, 1:3]) - (goal[-1, :2] - goal[0, :2])
                    )
                    * 1000,
                    box_yaw_rmse_deg=rms(np.degrees(np.unwrap(a[mask, 6] - a[0, 6]))),
                    drop=dropped,
                    box_tilt_max_deg=np.degrees(norm(a[mask, 4:6])).max(),
                    box_end_y_m=a[-1, 2],
                    box_end_z_m=a[-1, 3],
                    box_end_yaw_deg=np.degrees(a[-1, 6]),
                )
        if r.get("drop") is False:
            roll = hands(folder, t0, grid, r)
    return r, dict(
        t=grid,
        timeline=t,
        final_goal_distance=norm(
            (matrix(rows, "q", 6) - matrix([last], "goal", 6)).reshape(-1, 2, 3)[
                :, :, :2
            ]
        ).max(axis=1)
        * 1000,
        q=q,
        goal=goal,
        er=er,
        pos=pos,
        yaw=yaw,
        cen=cen,
        speed=speed,
        force=roll,
    )


def graphs(out, kind, runs):
    fig, axes = plt.subplots(3, 2, figsize=(13, 11), layout="constrained")
    axes = axes.ravel()
    fig.suptitle("Two-base tracking   /   " + kind, fontsize=19, fontweight="bold")
    seen = set()
    for r, d in runs:
        m = r["mode"]
        color = COLORS[m]
        label = NAMES[m] if m not in seen else None
        t = d["t"]
        if not seen:
            for j in (0, 3):
                axes[0].plot(
                    *d["goal"][:, j : j + 2].T,
                    ":",
                    c="#222",
                    lw=2.4,
                    label="Target" if j == 0 else None,
                )
        for j in (0, 1):
            axes[0].plot(
                *d["q"][:, 3 * j : 3 * j + 2].T,
                c=color,
                alpha=0.8,
                label=label if j == 0 else None,
            )
            axes[5].plot(
                t, d["speed"][:, j], "-" if j == 0 else "--", color=color, alpha=0.85
            )
            axes[1].plot(
                t,
                d["er"][:, j] * 1000,
                "-" if j == 0 else "--",
                color=color,
                alpha=0.85,
            )
        for k, v in enumerate(["pos", "yaw", "cen"], 2):
            axes[k].plot(t, d[v], c=color, alpha=0.85)
        seen.add(m)
    axes[0].set_xlabel("World X (m)")
    axes[0].legend(fontsize=9)
    for i, (ax, title) in enumerate(
        zip(
            axes,
            [
                "World Y (m)",
                "Relative X (solid) / Y (dashed)  (mm)",
                "Relative position norm (mm)",
                "Relative yaw (deg)",
                "Center error (mm)",
                "Speed R1 (solid) / R2 (dashed)  (m/s)",
            ],
        )
    ):
        ax.set_title(title, loc="left")
        if i:
            ax.set_xlabel("Simulation time (s)")
        ax.grid(alpha=0.22)
    fig.savefig(out / (kind + "_tracking.png"), dpi=155)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(9, 4), layout="constrained")
    for r, d in runs:
        t = d["timeline"]
        ix = t >= d["t"][-1] - 1.0
        ax.plot(
            t[ix],
            d["final_goal_distance"][ix],
            label=r["trial"],
            color=COLORS[r["mode"]],
            alpha=0.8,
        )
    ax.axvline(runs[0][1]["t"][-1], ls=":", color="#333")
    ax.axhline(10, ls="--", color="#333", label="10 mm position tolerance")
    ax.set(
        xlabel="Simulation time (s)",
        ylabel="Worst base position error (mm)",
        title="Distance to final target including settling / " + kind,
    )
    ax.set_ylim(bottom=0)
    ax.legend(fontsize=8, ncol=2)
    ax.grid(alpha=0.2)
    fig.savefig(out / (kind + "_settling.png"), dpi=150)
    plt.close(fig)
    valid = [(r, d) for r, d in runs if d["force"] is not None]
    if valid:
        fig, axes = plt.subplots(
            2, 2, figsize=(12, 7), layout="constrained", sharey=True
        )
        fig.suptitle("Horizontal internal force per hand   /   1 s trailing median")
        for j, ax in enumerate(axes.ravel()):
            ax.set_title(
                ["Robot 1 right", "Robot 1 left", "Robot 2 right", "Robot 2 left"][j]
            )
            for r, d in valid:
                m = r["mode"]
                ax.plot(
                    d["t"], d["force"][:, j], c=COLORS[m], alpha=0.8, label=NAMES[m]
                )
            ax.axhline(36.4, ls="--", c="#333", label="36.4 N")
            ax.set(xlabel="Simulation time (s)", ylabel="Internal force (N)")
            ax.grid(alpha=0.2)
        lines, labels = axes[0, 0].get_legend_handles_labels()
        by_name = dict(zip(labels, lines))
        axes[0, 0].legend(by_name.values(), by_name.keys(), fontsize=8)
        fig.savefig(out / (kind + "_force.png"), dpi=155)
        plt.close(fig)
    keys = [
        ("rel_rmse_mm", "Relative RMSE (mm)"),
        ("center_rmse_mm", "Center RMSE (mm)"),
        ("final_max_mm", "Final worst base (mm)"),
    ]
    if valid:
        keys.append(("force_peak_N", "Peak 1 s median (N)"))
    fig, axes = plt.subplots(
        1, len(keys), figsize=(4 * len(keys), 4), layout="constrained"
    )
    for ax, (key, title) in zip(axes, keys):
        ax.set_title(title)
        for i, m in enumerate(COLORS):
            a = [r[key] for r, d in runs if r["mode"] == m and key in r]
            if a:
                bars = ax.bar(
                    NAMES[m],
                    np.mean(a),
                    color=COLORS[m],
                    yerr=np.std(a, ddof=1) if len(a) > 1 else None,
                )
                offset = np.std(a, ddof=1) if len(a) > 1 else 0.0
                ax.text(
                    bars[0].get_x() + bars[0].get_width() / 2,
                    np.mean(a) + offset,
                    f"{np.mean(a):.3g}",
                    ha="center",
                    va="bottom",
                )
        ax.margins(y=0.22)
    fig.savefig(out / (kind + "_metrics.png"), dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("--duration", type=float, default=10.0)
    args = parser.parse_args()
    out = args.root / "analysis"
    out.mkdir(exist_ok=True)
    runs = [
        analyze(path.parent, args.duration)
        for path in sorted(args.root.glob("*/case.txt"))
        if (path.parent / "down.log").exists() and "legacy" not in path.read_text()
    ]
    table(out / "metrics.csv", [r for r, d in runs])
    summary = []
    for kind in sorted({r["experiment"] for r, d in runs}):
        group = [(r, d) for r, d in runs if r["experiment"] == kind and d is not None]
        if group:
            graphs(out, kind, group)
        for mode in COLORS:
            cases = [
                r for r, d in runs if r["mode"] == mode and r["experiment"] == kind
            ]
            if not cases:
                continue
            row = dict(
                experiment=kind,
                mode=mode,
                attempts=len(cases),
                done=sum(r["done"] for r in cases),
                goal=sum(r["done"] and r["at_goal"] for r in cases),
            )
            if kind == "carry":
                row["placed"] = sum(r["placement"] == "passed" for r in cases)
            for k in sorted(set().union(*(r.keys() for r in cases))):
                a = [r[k] for r in cases if isinstance(r.get(k), (float, np.floating))]
                if a:
                    row[k + "_n"] = len(a)
                    row[k + "_mean"] = np.mean(a)
                    row[k + "_std"] = np.std(a, ddof=1) if len(a) > 1 else None
            summary.append(row)
    table(out / "summary.csv", summary)


if __name__ == "__main__":
    main()
