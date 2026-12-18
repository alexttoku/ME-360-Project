# Sweep 2: anchor position x1
# Anchor 2 slides along the x-axis (x1 changes). Anchor 3 stays at (0, 6),
# and the platform and struts stay at Sauer's four-pose values (5, 5, 3).
# Count the poses for each x1, then use bisection on x1 to find where
# the number of poses changes.

import os
import csv

import numpy as np
import matplotlib.pyplot as plt

from grid_check import compare_grids
from stewart import new_checks, save_checks, strut_error, LENGTH_TOL
from stewart import base_geometry, f, find_poses, plot_all_poses

os.makedirs("output/sweep2", exist_ok=True)
p = [5, 5, 3]


def geometry_with_x1(x1):
    geo = base_geometry()
    geo['x1'] = x1
    return geo


checks = new_checks()


def count(x1):
    return len(find_poses(p, geometry_with_x1(x1), checks=checks))


# 1) count poses for x1 from 0.25 to 10
x1_values = np.round(np.arange(0.25, 10.0001, 0.01), 3)
counts = np.array([count(x1) for x1 in x1_values])
np.savetxt("output/sweep2/pose_count_vs_x1.csv", np.column_stack([x1_values, counts]),
           delimiter=",", header="x1,pose_count", comments="", fmt=["%.2f", "%d"])

# 2) find each transition with bisection on x1
transitions = []
for i in range(1, len(x1_values)):
    if counts[i] != counts[i-1]:
        a, b = x1_values[i-1], x1_values[i]
        while b - a > 1e-6:
            c = (a + b)/2
            if count(c) == counts[i-1]:
                a = c
            else:
                b = c
        transitions.append([(a + b)/2, counts[i-1], counts[i]])

# At x1 = 3, theta = 0, the first two strut equations coincide.
# Nearby the coarse scan misses a pair. Keep the raw observations labeled.
with open("output/sweep2/transitions.csv", "w", newline="") as file:
    writer = csv.writer(file)
    writer.writerow(["x1", "poses_before", "poses_after", "interpretation"])
    for x1, before, after in transitions:
        note = "observed change"
        if abs(x1 - 3) < 0.001:
            note = "scan artifact near x1 = 3"
        writer.writerow([round(x1, 6), before, after, note])
        print(f"x1 = {x1:.6f}: {before} -> {after} ({note})")

# Recover the two skipped positions for this exact geometry only.
# At theta=0, x^2 + y^2 = 25 and (x+3)^2 + (y-3)^2 = 9.
# Subtracting gives y = x + 17/3. Substitute into the first circle.
geo = geometry_with_x1(3)
offset = 17 / 3
span = np.sqrt(2 * p[0]**2 - offset**2)
with open("output/sweep2/zero_angle_poses.csv", "w", newline="") as file:
    writer = csv.writer(file)
    writer.writerow(["x1", "x", "y", "theta_rad", "max_length_error"])
    for x in [(-offset - span)/2, (-offset + span)/2]:
        y = x + offset
        error = strut_error([x, y, 0], p, geo)
        if error > LENGTH_TOL:
            raise AssertionError("Check the circle intersection at x1 = 3.")
        writer.writerow([3, x, y, 0, error])

save_checks("output/sweep2/verification.csv", checks)

# The count at exactly 3 excludes the two circle solutions above.
cases = []
for x1, expected in [(2.9999, 6), (3.0, 4), (3.0001, 6)]:
    cases.append((x1, p, geometry_with_x1(x1), expected))
compare_grids("output/sweep2/grid_check.csv", "x1", cases)

# 3) plots
fig = plt.figure(figsize=(7, 4))
plt.plot(x1_values, counts, linewidth=2)
plt.axvline(5, color='r', linestyle=':', label="Sauer's x1 = 5")
for t in transitions:
    if abs(t[0] - 3) > 0.001:
        plt.axvline(t[0], color='gray', linestyle='--', linewidth=0.7)
count_at_three = counts[x1_values == 3][0]
plt.plot(3, count_at_three, 'rx', markersize=8, label="Scan at 3 misses two poses")
plt.plot(3, count_at_three + 2, 'go', markersize=5, label="Including circle solutions")
plt.xlabel("anchor 2 position x1")
plt.ylabel("number of poses")
plt.yticks([0, 2, 4, 6])
plt.title("Sweep 2: number of poses vs x1  (anchor 3 at (0, 6), struts 5, 5, 3)")
plt.legend(loc="lower left", fontsize=8)
plt.grid(alpha=0.3)
plt.tight_layout()
plt.savefig("output/sweep2/pose_count_vs_x1.png", dpi=150)
plt.close(fig)

# f(theta) and the poses for a few x1 values
theta = np.linspace(-np.pi, np.pi, 2000)
fig = plt.figure(figsize=(7, 4))
for x1 in [2.0, 3.01, 5.0, 7.0]:   # 3.01 is inside the narrow 6-pose window
    geo = geometry_with_x1(x1)
    poses = find_poses(p, geo)
    plt.plot(theta, f(theta, p, geo), label=f"x1 = {x1} ({len(poses)} poses)")
    plot_all_poses(poses, geo, p, f"output/sweep2/poses_x1_{x1}.png",
                   f"x1 = {x1}: {len(poses)} poses")
plt.axhline(0, color='k', linewidth=0.8)
plt.xlabel("theta (rad)")
plt.ylabel("f(theta)")
plt.legend()
plt.grid(alpha=0.3)
plt.tight_layout()
plt.savefig("output/sweep2/f_theta_examples.png", dpi=150)
plt.close(fig)
