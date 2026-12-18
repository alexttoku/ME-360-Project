# Sweep 3: platform size
# Make the whole triangle bigger or smaller by multiplying L1, L2, L3 by a
# scale factor s. The angle gamma stays at pi/4, and the anchors and struts
# stay at Sauer's four-pose values. Count the poses for each s, then use
# bisection on s to find where the number of poses changes.

import os

import numpy as np
import matplotlib.pyplot as plt

from grid_check import compare_grids
from stewart import new_checks, save_checks
from stewart import base_geometry, f, find_poses, plot_all_poses

os.makedirs("output/sweep3", exist_ok=True)
p = [5, 5, 3]
base = base_geometry()


def scaled_geometry(s):
    geo = base_geometry()
    geo['L1'], geo['L2'], geo['L3'] = s*base['L1'], s*base['L2'], s*base['L3']
    return geo


checks = new_checks()


def count(s):
    return len(find_poses(p, scaled_geometry(s), checks=checks))


# 1) count poses for s from 0.2 to 2.0
s_values = np.round(np.arange(0.2, 2.0001, 0.005), 3)
counts = np.array([count(s) for s in s_values])
np.savetxt("output/sweep3/pose_count_vs_scale.csv", np.column_stack([s_values, counts]),
           delimiter=",", header="scale,pose_count", comments="", fmt=["%.3f", "%d"])

# 2) find each transition with bisection on s
transitions = []
for i in range(1, len(s_values)):
    if counts[i] != counts[i-1]:
        a, b = s_values[i-1], s_values[i]
        while b - a > 1e-6:
            c = (a + b)/2
            if count(c) == counts[i-1]:
                a = c
            else:
                b = c
        transitions.append([(a + b)/2, counts[i-1], counts[i]])

print("Transitions (scale, poses before, poses after):")
for t in transitions:
    print(f"  s = {t[0]:.6f}: {t[1]} -> {t[2]} poses")
np.savetxt("output/sweep3/transitions.csv", np.array(transitions), delimiter=",",
           header="scale,poses_before,poses_after", comments="", fmt=["%.6f", "%d", "%d"])

save_checks("output/sweep3/verification.csv", checks)

# Check both edges of the small four-pose window.
cases = []
for scale, expected in [(0.300, 2), (0.301, 4), (0.305, 4), (0.313, 4), (0.314, 2)]:
    cases.append((scale, p, scaled_geometry(scale), expected))
compare_grids("output/sweep3/grid_check.csv", "scale", cases)

# 3) plots
fig = plt.figure(figsize=(7, 4))
plt.plot(s_values, counts, linewidth=2)
plt.axvline(1.0, color='r', linestyle=':', label="Sauer's size (s = 1)")
for t in transitions:
    plt.axvline(t[0], color='gray', linestyle='--', linewidth=0.7)
plt.xlabel("platform scale factor s")
plt.ylabel("number of poses")
plt.yticks([0, 2, 4, 6])
plt.title("Sweep 3: number of poses vs platform size  (gamma = pi/4, struts 5, 5, 3)")
plt.legend()
plt.grid(alpha=0.3)
plt.tight_layout()
plt.savefig("output/sweep3/pose_count_vs_scale.png", dpi=150)
plt.close(fig)

# f(theta) and the poses for a few sizes
theta = np.linspace(-np.pi, np.pi, 2000)
fig = plt.figure(figsize=(7, 4))
for s in [0.5, 1.0, 1.6]:
    geo = scaled_geometry(s)
    poses = find_poses(p, geo)
    plt.plot(theta, f(theta, p, geo), label=f"s = {s} ({len(poses)} poses)")
    plot_all_poses(poses, geo, p, f"output/sweep3/poses_scale_{s}.png",
                   f"scale s = {s}: {len(poses)} poses")
plt.axhline(0, color='k', linewidth=0.8)
plt.xlabel("theta (rad)")
plt.ylabel("f(theta)")
plt.legend()
plt.grid(alpha=0.3)
plt.tight_layout()
plt.savefig("output/sweep3/f_theta_examples.png", dpi=150)
plt.close(fig)
