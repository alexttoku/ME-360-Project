# Check stewart.py against Sauer's examples (Reality Check 1) and make the
# validation figures for the report.

import os
import csv
from stewart import new_checks, save_checks, strut_error, LENGTH_TOL
import numpy as np
import matplotlib.pyplot as plt
from stewart import base_geometry, f, find_poses, plot_all_poses

os.makedirs("output/textbook", exist_ok=True)

cases = [
    # name, geometry, strut lengths, expected number of poses
    ("two_pose", {'x1': 4, 'x2': 0, 'y2': 4, 'L1': 2, 'L2': np.sqrt(2), 'L3': np.sqrt(2),
                  'gamma': np.pi/2}, [np.sqrt(5), np.sqrt(5), np.sqrt(5)], 2),
    ("four_pose", base_geometry(), [5, 5, 3], 4),
    ("six_pose", base_geometry(), [5, 7, 3], 6),
]

theta = np.linspace(-np.pi, np.pi, 2000)
checks = new_checks()
rows = []
for name, geo, p, expected in cases:
    poses = find_poses(p, geo, checks=checks)
    if len(poses) != expected:
        raise AssertionError(f"{name}: expected {expected} poses, got {len(poses)}")
    if name == "two_pose":
        angles = [pose[2] for pose in poses]
        if not np.allclose(angles, [-np.pi/4, np.pi/4], rtol=0, atol=1e-12):
            raise AssertionError(f"Wrong textbook angles: {angles}")
    worst = max(strut_error(q, p, geo) for q in poses)
    if worst > LENGTH_TOL:
        raise AssertionError(f"{name}: strut error {worst}")
    print(f"{name}: expected {expected} poses, found {len(poses)}, "
          f"largest strut-length error = {worst:.1e}")
    for k, (x, y, th) in enumerate(poses, start=1):
        rows.append([name, k, x, y, th, strut_error([x, y, th], p, geo)])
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

with open("output/textbook/poses.csv", "w", newline="") as file:
    writer = csv.writer(file)
    writer.writerow(["case", "pose", "x", "y", "theta_rad", "max_length_error"])
    writer.writerows(rows)
save_checks("output/textbook/verification.csv", checks)
print("PASS: textbook counts, angles and lengths")
