# Sweep 2: anchor position x1
# Anchor 2 slides along the x-axis (x1 changes). Anchor 3 stays at (0, 6),
# and the platform and struts stay at Sauer's four-pose values (5, 5, 3).
# Count the poses for each x1, then use bisection on x1 to find exactly where
# the number of poses changes.

import os
import numpy as np
import matplotlib.pyplot as plt
from stewart import base_geometry, f, find_poses, plot_all_poses

os.makedirs("output/sweep2", exist_ok=True)
p = [5, 5, 3]


def geometry_with_x1(x1):
    geo = base_geometry()
    geo['x1'] = x1
    return geo


def count(x1):
    return len(find_poses(p, geometry_with_x1(x1)))


# 1) count poses for x1 from 0.25 to 10
x1_values = np.arange(0.25, 10.0001, 0.01)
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

# Note: the solver reports 6 -> 4 -> 6 within about 0.00014 of x1 = 3. That blip
# is NOT real. Near x1 = 3 two of the six roots are closer together (~0.0001 rad)
# than the theta grid spacing (~0.0003 rad), so the sign-change scan misses the
# pair. A 100x finer grid finds all 6. Exactly at x1 = 3, D = 0 (singular pose).
print("Transitions (x1, poses before, poses after):")
for t in transitions:
    print(f"  x1 = {t[0]:.6f}: {t[1]} -> {t[2]} poses")
np.savetxt("output/sweep2/transitions.csv", np.array(transitions), delimiter=",",
           header="x1,poses_before,poses_after", comments="", fmt=["%.6f", "%d", "%d"])

# 3) plots
fig = plt.figure(figsize=(7, 4))
plt.plot(x1_values, counts, linewidth=2)
plt.axvline(5, color='r', linestyle=':', label="Sauer's x1 = 5")
for t in transitions:
    plt.axvline(t[0], color='gray', linestyle='--', linewidth=0.7)
plt.xlabel("anchor 2 position x1")
plt.ylabel("number of poses")
plt.yticks([0, 2, 4, 6])
plt.title("Sweep 2: number of poses vs x1  (anchor 3 at (0, 6), struts 5, 5, 3)")
plt.legend()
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
