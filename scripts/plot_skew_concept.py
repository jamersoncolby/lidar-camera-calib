#!/usr/bin/env python3
"""Concept figure: what LiDAR motion skew looks like, and what deskewing fixes.

Simulates one 0.1 s clockwise sweep of a spinning LiDAR on a car driving through a
rectangular courtyard (15 m/s forward, turning left at 0.5 rad/s). Each beam is ray-cast
from the car's pose at the instant that beam fired.

  left:  raw scan, every point plotted as if measured at the scan end (t_ref)  -> walls skewed
  right: deskewed, each point moved through its own pose into the t_ref frame -> walls straight

Output: docs/media/skew_concept.png. Run from the repo root:  python3 scripts/plot_skew_concept.py
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# Scene: axis-aligned courtyard walls in the world frame (meters).
X_MIN, X_MAX, Y_MIN, Y_MAX = -12.0, 18.0, -7.0, 7.0

# Motion during the sweep.
SPEED = 15.0  # m/s along body +x
YAW_RATE = 0.5  # rad/s (turning left)
T_START, T_END = 0.0, 0.1
SEAM = np.pi  # sweep starts and ends straight behind the car
N_BEAMS = 1800


def pose(t):
    """T_world_body(t) for constant speed and yaw rate, starting at the origin facing +x."""
    yaw = YAW_RATE * t
    if abs(YAW_RATE) < 1e-12:
        p = np.array([SPEED * t, 0.0])
    else:
        r = SPEED / YAW_RATE
        p = np.array([r * np.sin(yaw), r * (1.0 - np.cos(yaw))])
    return p, yaw


def rot(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s], [s, c]])


def raycast(origin, direction):
    """Distance along `direction` from `origin` (inside the box) to the first wall."""
    hits = []
    for axis, lo, hi in ((0, X_MIN, X_MAX), (1, Y_MIN, Y_MAX)):
        d = direction[axis]
        if abs(d) > 1e-12:
            for wall in (lo, hi):
                s = (wall - origin[axis]) / d
                if s > 0:
                    hits.append(s)
    return min(hits)


def main():
    p_ref, yaw_ref = pose(T_END)
    R_ref = rot(yaw_ref)

    raw, deskewed = [], []
    for k in range(N_BEAMS):
        frac = k / N_BEAMS
        t_i = T_START + frac * (T_END - T_START)
        az = SEAM - frac * 2.0 * np.pi  # clockwise: azimuth decreases over time
        p_i, yaw_i = pose(t_i)
        R_i = rot(yaw_i)

        # Measurement: hit point expressed in the sensor frame at its own time t_i.
        d_world = R_i @ np.array([np.cos(az), np.sin(az)])
        hit_world = p_i + raycast(p_i, d_world) * d_world
        p_sensor_i = R_i.T @ (hit_world - p_i)

        # Raw: treat p_sensor_i as if it were already in the t_ref frame (what an un-deskewed
        # pipeline implicitly does).
        raw.append(p_sensor_i)
        # Deskewed: sensor(t_i) -> world -> sensor(t_ref).
        p_world = R_i @ p_sensor_i + p_i
        deskewed.append(R_ref.T @ (p_world - p_ref))

    raw, deskewed = np.array(raw), np.array(deskewed)

    # True walls in the t_ref sensor frame, for reference.
    corners = np.array([[X_MIN, Y_MIN], [X_MAX, Y_MIN], [X_MAX, Y_MAX], [X_MIN, Y_MAX], [X_MIN, Y_MIN]])
    walls_ref = (R_ref.T @ (corners - p_ref).T).T

    fig, axes = plt.subplots(1, 2, figsize=(12, 5.2), sharex=True, sharey=True)
    for ax, pts, title, color in (
        (axes[0], raw, "Raw scan (no deskew)", "#c0392b"),
        (axes[1], deskewed, "After deskew", "#1f6fb2"),
    ):
        ax.plot(walls_ref[:, 0], walls_ref[:, 1], color="0.6", lw=1.2, ls="--", label="true walls")
        ax.scatter(pts[:, 0], pts[:, 1], s=2, color=color, label="LiDAR points")
        ax.scatter([pts[0, 0], pts[-1, 0]], [pts[0, 1], pts[-1, 1]], s=40, facecolors="none",
                   edgecolors="k", lw=1.2, label="first / last point (seam)")
        ax.plot([0], [0], marker=(3, 0, -90), ms=12, color="k")
        ax.annotate("car at t_ref\n(facing +x)", (0, 0), (1.0, -2.2), fontsize=9)
        ax.set_title(title)
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
        ax.set_xlabel("x forward [m]")
    axes[0].set_ylabel("y left [m]")
    axes[0].legend(loc="upper left", fontsize=8)
    fig.suptitle(
        f"One 0.1 s sweep while driving {SPEED:.0f} m/s and turning {YAW_RATE} rad/s "
        f"(car moves {SPEED * (T_END - T_START):.1f} m during the scan)",
        fontsize=11,
    )
    fig.tight_layout()

    out = Path("docs/media/skew_concept.png")
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150, bbox_inches="tight")
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
