"""Save the planned Phase 4 curve and motion profile."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from curved_reference import DURATION_S, sample
from experiment_config import TAG_X_M, TAG_Y_M, GOAL_X_M, GOAL_Y_M

times = np.linspace(0.0, DURATION_S, 261)
points = np.array([sample(t) for t in times])
x, y, heading, speed, turn_rate = points.T

fig, axes = plt.subplots(1, 2, figsize=(11, 4.4))

ax = axes[0]
ax.plot(x, y, color="tab:blue", linewidth=2.5, label="Planned curve")
ax.scatter([0, GOAL_X_M, TAG_X_M],
           [0, GOAL_Y_M, TAG_Y_M],
           c=["black", "tab:green", "tab:orange"], zorder=3)
ax.annotate("Start (0, 0)", (0, 0), xytext=(0.12, -0.12))
ax.annotate("Goal (2.005, 0.700)", (GOAL_X_M, GOAL_Y_M),
            xytext=(1.03, 0.91))
ax.annotate("T3 on box", (TAG_X_M, TAG_Y_M),
            xytext=(2.08, 0.43))
ax.arrow(0, 0, 0.20, 0, head_width=0.035, color="black")
ax.arrow(GOAL_X_M, GOAL_Y_M, 0.16, 0,
         head_width=0.035, color="tab:green")
ax.set(xlabel="x forward (m)", ylabel="y left (m)",
       title="Planned curved route")
ax.set_xlim(-0.15, 2.65)
ax.set_ylim(-0.20, 1.10)
ax.set_aspect("equal", adjustable="box")
ax.grid(True, alpha=0.3)
ax.legend(loc="upper left")

ax = axes[1]
ax.plot(times, speed, color="tab:blue", label="Forward speed")
ax.set(xlabel="Time (s)", ylabel="Speed (m/s)",
       title="Planned speed and heading")
ax.grid(True, alpha=0.3)
right = ax.twinx()
right.plot(times, np.degrees(heading), color="tab:orange",
           label="Heading")
right.set_ylabel("Heading (degrees)")
ax.legend(loc="upper left")
right.legend(loc="upper right")

fig.text(0.5, 0.015,
         "Planned reference only; actual trajectories will be recorded in trials.",
         ha="center", fontsize=9)
fig.tight_layout(rect=(0, 0.045, 1, 1))

output = Path.home() / "robomaster_phase4/figures/planned_curve.png"
output.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(output, dpi=250)
print("Saved:", output)
print(f"Maximum planned speed: {speed.max():.3f} m/s")
print(f"Maximum planned heading: {np.degrees(heading.max()):.1f} degrees")
