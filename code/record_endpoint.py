"""Record a tape endpoint for one successful Phase 4 trial."""
import argparse
import csv
from pathlib import Path

from experiment_config import (
    ROBOT_CENTRE_TO_FRONT_M, TAG_X_M, TAG_Y_M,
)

parser = argparse.ArgumentParser()
parser.add_argument("run", type=int, help="Run number, 1 to 10")
parser.add_argument("centre_to_box_cm", type=float,
                    help="Robot centre to box face, measured along x")
parser.add_argument("left_of_tag_cm", type=float,
                    help="Robot centre left of tag centreline; negative if right")
parser.add_argument("parallel", choices=("yes", "no", "uncertain"),
                    help="Does the robot face roughly parallel to its start?")
args = parser.parse_args()

if not 1 <= args.run <= 10:
    parser.error("Run number must be 1 to 10")
if not ROBOT_CENTRE_TO_FRONT_M * 100 < args.centre_to_box_cm < 300:
    parser.error("Centre-to-box distance is outside the expected range")
if abs(args.left_of_tag_cm) > 100:
    parser.error("Check the left/right measurement")

folder = Path.home() / "robomaster_phase4/logs"
label = f"run{args.run:02d}"
files = list(folder.glob(f"{label}_*.csv"))
if not files:
    raise SystemExit(f"No {label} pilot CSV found")

pilot = max(files, key=lambda p: p.stat().st_mtime)
with pilot.open(newline="") as file:
    last = list(csv.DictReader(file))[-1]
if last["state"] != "GOAL_REACHED":
    raise SystemExit(f"Not counted: pilot ended in {last['state']}")
if int(last["bearing_updates"]) == 0:
    raise SystemExit("Not counted: no camera bearing corrections")

ledger = folder / "ground_truth.csv"
columns = (
    "run", "pilot_csv", "centre_to_box_cm", "left_of_tag_cm",
    "actual_x_m", "actual_y_m", "front_gap_cm", "parallel",
)
existing = []
if ledger.exists():
    with ledger.open(newline="") as file:
        reader = csv.DictReader(file)
        if tuple(reader.fieldnames or ()) != columns:
            raise SystemExit("Existing ground-truth header differs; file unchanged")
        existing = list(reader)
if any(row["run"] == label for row in existing):
    raise SystemExit(f"{label} already recorded; file unchanged")

x = TAG_X_M - args.centre_to_box_cm / 100
y = TAG_Y_M + args.left_of_tag_cm / 100
gap = args.centre_to_box_cm - ROBOT_CENTRE_TO_FRONT_M * 100
entry = {
    "run": label,
    "pilot_csv": pilot.name,
    "centre_to_box_cm": args.centre_to_box_cm,
    "left_of_tag_cm": args.left_of_tag_cm,
    "actual_x_m": round(x, 4),
    "actual_y_m": round(y, 4),
    "front_gap_cm": round(gap, 2),
    "parallel": args.parallel,
}
with ledger.open("a", newline="") as file:
    writer = csv.DictWriter(file, fieldnames=columns)
    if not existing:
        writer.writeheader()
    writer.writerow(entry)

print("Recorded:", label, "from", pilot.name)
print(f"Approximate tape endpoint: x={x:.3f} m, y={y:.3f} m")
print(f"Approximate front gap: {gap:.1f} cm")
print("Saved:", ledger)
