# Check stewart.py against Sauer's examples (Reality Check 1) and make the
# validation figures for the report.

import os
import numpy as np
import matplotlib.pyplot as plt
from stewart import base_geometry, f, find_poses, strut_lengths, plot_all_poses

os.makedirs("output/textbook", exist_ok=True)

cases = [
    # name, geometry, strut lengths, expected number of poses
    ("two_pose", {'x1': 4, 'x2': 0, 'y2': 4, 'L1': 2, 'L2': np.sqrt(2), 'L3': np.sqrt(2),
                  'gamma': np.pi/2}, [np.sqrt(5), np.sqrt(5), np.sqrt(5)], 2),
    ("four_pose", base_geometry(), [5, 5, 3], 4),
    ("six_pose", base_geometry(), [5, 7, 3], 6),
]

theta = np.linspace(-np.pi, np.pi, 2000)
for name, geo, p, expected in cases:
    poses = find_poses(p, geo)
    worst = max(np.max(np.abs(strut_lengths(x, y, th, geo) - np.array(p))) for x, y, th in poses)
    print(f"{name}: expected {expected} poses, found {len(poses)}, "
          f"largest strut-length error = {worst:.1e}")
    for k, (x, y, th) in enumerate(poses, start=1):
        print(f"   pose {k}: theta = {th:8.4f}, x = {x:8.4f}, y = {y:8.4f}")

    # f(theta) with the roots marked
    fig = plt.figure(figsize=(7, 4))
    plt.plot(theta, f(theta, p, geo))
    plt.plot([q[2] for q in poses], np.zeros(len(poses)), 'ro', label="roots")
    plt.axhline(0, color='k', linewidth=0.8)
    plt.xlabel("theta (rad)")
    plt.ylabel("f(theta)")
    plt.title(f"f(theta) for the {name.replace('_', '-')} example")
    plt.legend()
    plt.grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig(f"output/textbook/{name}_f_theta.png", dpi=150)
    plt.close(fig)

    # the poses
    plot_all_poses(poses, geo, p, f"output/textbook/{name}_poses.png",
                   f"{name.replace('_', '-')} example: {len(poses)} poses")

print("Sauer's Figure 1.15 answer: theta = +/- pi/4 =", round(np.pi/4, 6))
