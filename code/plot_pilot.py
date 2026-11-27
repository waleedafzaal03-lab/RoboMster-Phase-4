"""Plot the uncounted Phase 4 pilot and approximate tape endpoint."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from curved_reference import DURATION_S, sample
from experiment_config import GOAL_X_M, GOAL_Y_M, TAG_X_M, TAG_Y_M

root = Path.home() / "robomaster_phase4"
path = max((root / "logs").glob("pilot_full01_*.csv"),
           key=lambda p: p.stat().st_mtime)
with path.open(newline="") as file:
    rows = [r for r in csv.DictReader(file)
            if r["ekf_x_m"] and r["odom_x_m"]]

def values(name):
    return np.array([float(r[name]) for r in rows])

t = values("active_s")
ref = np.array([sample(s)[:2] for s in np.linspace(0, DURATION_S, 300)])
tape_x = TAG_X_M - 0.360
tape_y = TAG_Y_M + 0.005

fig, (ax, side) = plt.subplots(1, 2, figsize=(13, 5))
ax.plot(ref[:, 0], ref[:, 1], "k--", label="Planned curve")
ax.plot(values("odom_x_m"), values("odom_y_m"), label="Odometry only")
ax.plot(values("ekf_x_m"), values("ekf_y_m"), label="Camera-corrected EKF")
ax.scatter([GOAL_X_M], [GOAL_Y_M], marker="x", s=110,
           color="black", label="Planned goal")
ax.scatter([tape_x], [tape_y], marker="*", s=150,
           color="purple", label="Approximate tape endpoint")
ax.scatter([TAG_X_M], [TAG_Y_M], marker="s", s=80,
           color="red", label="T3 on box")
ax.set(xlabel="Forward x (m)", ylabel="Left y (m)",
       title="Curved path: top view")
ax.set_aspect("equal", adjustable="box")
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8, loc="upper left")

side.plot(t, values("odom_y_m"), label="Odometry only")
side.plot(t, values("ekf_y_m"), label="Camera-corrected EKF")
side.plot(t, values("ref_y_m"), "k--", label="Planned y")
side.scatter([t[-1]], [tape_y], marker="*", s=150,
             color="purple", label="Approximate tape y")
side.set(xlabel="Active time (s)", ylabel="Left y (m)",
         title="Sideways position during pilot")
side.grid(True, alpha=0.3)
side.legend(fontsize=8)

fig.suptitle("Phase 4 uncounted pilot — GOAL_REACHED")
fig.tight_layout()
out = root / "figures" / "pilot_full01_trajectories.png"
out.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(out, dpi=180)
plt.close(fig)
print("Saved:", out)
print("Rows plotted:", len(rows))
