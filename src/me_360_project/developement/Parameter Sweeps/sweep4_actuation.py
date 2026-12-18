# Sweep 4: move all three struts at the same time
#   Part A: pick a smooth platform motion, get the strut lengths from inverse
#           kinematics, then recover the motion from ONLY the strut lengths using
#           the forward solver. At each time step there are several poses, so we
#           have to pick the right one (track it).
#   Part B: can strut motion move the platform from one pose to a different pose?
#           Lengthen p2 until our pose merges with another one, then shorten p2
#           and follow the other branch back to p2 = 5.
#   Animations are saved as GIFs.

import csv
import os

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from stewart import new_checks, save_checks, strut_error
from stewart import base_geometry, find_poses, strut_lengths, corners, plot_platform

os.makedirs("output/sweep4", exist_ok=True)
geo = base_geometry()


def angle_diff(a, b):
    # difference between two angles, wrapped to [-pi, pi]
    return (a - b + np.pi) % (2*np.pi) - np.pi


def distance(pose_a, pose_b):
    # Tracking score only: one unit of distance has the same weight as one radian.
    return np.hypot(pose_a[0] - pose_b[0], pose_a[1] - pose_b[1]) + abs(angle_diff(pose_a[2], pose_b[2]))


def closest(poses, guess):
    best = poses[0]
    for q in poses:
        if distance(q, guess) < distance(best, guess):
            best = q
    return best


def animate(poses, labels, filename, title):
    fig = plt.figure(figsize=(5.5, 5.5))
    ax = plt.gca()

    def draw(k):
        ax.clear()
        plot_platform(poses[k][0], poses[k][1], poses[k][2], geo, ax, title)
        ax.set_xlim(-6, 8)
        ax.set_ylim(-1, 10)
        ax.text(-5.5, 9.2, labels[k])

    anim = FuncAnimation(fig, draw, frames=len(poses))
    anim.save(filename, writer=PillowWriter(fps=20))
    plt.close(fig)


# ---------------------------------------------------------------------------
# Part A: prescribed motion
# ---------------------------------------------------------------------------
checks = new_checks()
start = find_poses([5, 5, 3], geo, checks=checks)[1]          # second of Sauer's four poses
# One cycle of the motion, split into 720 intervals, 721 samples (0.5 degrees of phase each).
# Corner 1 traces an ellipse while the platform rocks +/- pi/9 (20 degrees).
T = 10.0                              # seconds per cycle
t = np.linspace(0, T, 721)
w = 2*np.pi/T
x_true = start[0] + 0.8*np.sin(w*t)
y_true = start[1] + 0.5*(1 - np.cos(w*t))
theta_true = start[2] + (np.pi/9)*np.sin(w*t)

# strut lengths needed for this motion (inverse kinematics)
p_hist = np.array([strut_lengths(x_true[k], y_true[k], theta_true[k], geo) for k in range(len(t))])

# Method 1 (naive): pick the pose closest to the previous pose
# Method 2 (predictor): guess the next pose by assuming the platform keeps
#                       moving the same way: guess = 2*(last pose) - (pose before)
naive = [start]
predictor = [start]
pose_counts = [len(find_poses(p_hist[0], geo, checks=checks))]
for k in range(1, len(t)):
    poses = find_poses(p_hist[k], geo, checks=checks)
    pose_counts.append(len(poses))
    naive.append(closest(poses, naive[-1]))
    if k == 1:
        guess = predictor[-1]
    else:
        guess = 2*np.array(predictor[-1]) - np.array(predictor[-2])
    predictor.append(closest(poses, guess))
naive = np.array(naive)
predictor = np.array(predictor)

true = np.column_stack([x_true, y_true, theta_true])
err_naive = np.array([distance(naive[k], true[k]) for k in range(len(t))])
err_pred = np.array([distance(predictor[k], true[k]) for k in range(len(t))])
theta_err = np.max(np.abs(predictor[:, 2] - theta_true))
print(f"Part A: poses available at each step: {min(pose_counts)} to {max(pose_counts)}")
print(f"Part A: largest theta error with predictor tracking = {theta_err:.2e} rad")
print(f"Part A: largest error, naive tracking = {err_naive.max():.2e}, "
      f"predictor tracking = {err_pred.max():.2e}")
if err_naive.max() > 1e-6:
    print(f"  naive tracking jumps to the wrong pose at t = {t[np.argmax(err_naive > 1e-6)]:.2f}")

# Keep position and angle errors separate because they have different units.
with open("output/sweep4/A_tracking.csv", "w", newline="") as file:
    writer = csv.writer(file)
    writer.writerow(["time_s", "p1", "p2", "p3", "pose_count", "target_theta",
                     "naive_theta", "predictor_selected_theta", "naive_position_error",
                     "predictor_position_error", "naive_angle_error_rad", "predictor_angle_error_rad"])
    for k in range(len(t)):
        p1, p2, p3 = p_hist[k]
        row = [t[k], p1, p2, p3, pose_counts[k], theta_true[k], naive[k, 2], predictor[k, 2]]
        for track in [naive, predictor]:
            row.append(np.hypot(track[k, 0] - x_true[k], track[k, 1] - y_true[k]))
        for track in [naive, predictor]:
            row.append(abs(track[k, 2] - theta_true[k]))
        writer.writerow(row)
save_checks("output/sweep4/A_verification.csv", checks)
if min(pose_counts) != 4 or max(pose_counts) != 4 or theta_err > 1e-12:
    raise AssertionError("Check the recovered poses and angle errors in A_tracking.csv")

fig = plt.figure(figsize=(7, 4))
for i in range(3):
    plt.plot(t, p_hist[:, i], label=f"p{i+1}")
plt.xlabel("time (s)")
plt.ylabel("strut length")
plt.title("Sweep 4A: strut lengths for the prescribed motion")
plt.legend()
plt.grid(alpha=0.3)
plt.tight_layout()
plt.savefig("output/sweep4/A_strut_lengths.png", dpi=150)
plt.close(fig)

fig = plt.figure(figsize=(7, 4))
plt.plot(t, theta_true, 'k--', linewidth=1, zorder=3, label="prescribed theta")
plt.plot(t, naive[:, 2], 'r', label="naive tracking")
plt.plot(t, predictor[:, 2], 'b', linewidth=2, label="predictor tracking")
plt.xlabel("time (s)")
plt.ylabel("theta (rad)")
plt.title("Sweep 4A: angle recovered from strut lengths only")
plt.legend()
plt.grid(alpha=0.3)
plt.tight_layout()
plt.savefig("output/sweep4/A_theta_tracking.png", dpi=150)
plt.close(fig)

fig = plt.figure(figsize=(6, 6))
u = np.array([corners(q[0], q[1], q[2], geo)[0] for q in predictor])
v = np.array([corners(q[0], q[1], q[2], geo)[1] for q in predictor])
for i in range(3):
    plt.plot(u[:, i], v[:, i], label=f"corner {i+1}")
plot_platform(predictor[0][0], predictor[0][1], predictor[0][2], geo,
              title="Sweep 4A: paths of the 3 corners (platform at t = 0)")
plt.legend()
plt.tight_layout()
plt.savefig("output/sweep4/A_corner_paths.png", dpi=150)
plt.close(fig)

animate(predictor[::4], [f"t = {tk:.2f} s" for tk in t[::4]], "output/sweep4/A_motion.gif",
        "Sweep 4A: prescribed motion")

# ---------------------------------------------------------------------------
# Part B: switching between poses
# ---------------------------------------------------------------------------
# Each path revisits the same lengths. Solve once per length and reuse the poses.
checks = new_checks()
fine_step = 0.001
p2_grid = np.round(5 + fine_step * np.arange(4301), 3)  # 5 through 9.3
solutions = []
for p2 in p2_grid:
    solutions.append(find_poses([5, p2, 3], geo, checks=checks))
starts = solutions[0]


def follow_path(start_pose, stride):
    """Move by one or two grid cells at a time. Return to p2 = 5."""
    index = 0
    pose = start_pose
    path = [[5.0] + pose]
    turns = []
    # Stop with a clear error if a changed geometry causes repeated reversals.
    for attempt in range(4 * len(p2_grid)):
        next_index = index + stride
        if next_index < 0 or next_index >= len(p2_grid):
            raise ValueError("Increase the upper limit of the p2 grid.")
        candidates = solutions[next_index]
        lost_branch = len(candidates) == 0
        if candidates:
            best = closest(candidates, pose)
            lost_branch = abs(angle_diff(best[2], pose[2])) > 0.2
        if lost_branch:
            # The next sample lost this branch. Estimate the turn at the last
            # successful sample and choose the nearest other pose there.
            others = [q for q in solutions[index] if distance(q, pose) > 1e-9]
            if not others:
                raise ValueError(f"No neighboring branch at p2 = {p2_grid[index]}")
            pose = closest(others, pose)
            turns.append(p2_grid[index])
            stride = -stride
        else:
            pose = best
            index = next_index
        path.append([p2_grid[index]] + pose)
        if index == 0:
            return np.array(path), turns
    raise ValueError("Path did not return to p2 = 5.")


# Run sweep1_p2.py first to regenerate the reference file.
# Compare both step sizes against the independently refined Sweep 1 transitions.
boundaries = np.loadtxt("output/sweep1/transitions.csv", delimiter=",", skiprows=1, usecols=0)
paths = []
summary = []
reversals = []
for stride in [2, 1]:
    step = stride * fine_step
    for m, start_pose in enumerate(starts, start=1):
        path, turns = follow_path(start_pose, stride)
        final = path[-1, 1:]
        end = 1 + np.argmin([distance(q, final) for q in starts])
        error = strut_error(final, [5, 5, 3], geo)
        summary.append([step, m, end, len(turns), path[-1, 0], error])
        print(f"Step {step}: pose {m} to {end}, turns at", np.round(turns, 3))
        for number, turn in enumerate(turns, start=1):
            nearest = boundaries[np.argmin(abs(boundaries - turn))]
            reversals.append([step, m, number, turn, nearest, abs(turn - nearest)])
        if stride == 2:
            paths.append(path)

with open("output/sweep4/B_switches.csv", "w", newline="") as file:
    writer = csv.writer(file)
    writer.writerow(["step", "start_pose", "end_pose", "turns", "final_p2", "max_final_strut_error"])
    writer.writerows(summary)
with open("output/sweep4/B_reversals.csv", "w", newline="") as file:
    writer = csv.writer(file)
    writer.writerow(["step", "start_pose", "turn_number", "p2", "sweep1_transition", "absolute_difference"])
    writer.writerows(reversals)

if [row[3] for row in summary] != [3, 3, 1, 1] * 2:
    raise AssertionError("Unexpected reversal counts. Check B_reversals.csv.")
if [row[2] for row in summary] != [2, 1, 4, 3] * 2:
    raise AssertionError("Unexpected return poses. Check B_switches.csv.")
for row in reversals:
    if row[-1] > row[0] + 1e-6:
        raise AssertionError(f"Turn more than one step from a Sweep 1 transition: {row}")

# all poses for a range of p2 (gray), with the switching paths on top
fig = plt.figure(figsize=(7.5, 4.5))
background_p2 = []
background_theta = []
for p2 in np.arange(3.0, 9.8, 0.01):
    for q in find_poses([5, p2, 3], geo, checks=checks):
        background_p2.append(p2)
        background_theta.append(q[2])
save_checks("output/sweep4/B_verification.csv", checks)
plt.scatter(background_p2, background_theta, color="lightgray", s=3)
# Each pair shares one path, traversed in opposite directions.
plt.plot(paths[0][:, 0], paths[0][:, 3], label="poses 1 and 2")
plt.plot(paths[2][:, 0], paths[2][:, 3], label="poses 3 and 4")
plt.axvline(5, color='k', linestyle=':')
plt.xlabel("p2")
plt.ylabel("theta (rad)")
plt.title("Sweep 4B: detected angles and estimated switching paths")
plt.legend(loc="lower right")
plt.grid(alpha=0.3)
plt.tight_layout()
plt.savefig("output/sweep4/B_branches.png", dpi=150)
plt.close(fig)

# animation of the first switch (pose 1 -> other pose)
path = paths[0]
frames = np.linspace(0, len(path) - 1, 160).astype(int)
animate([path[k, 1:] for k in frames], [f"p2 = {path[k, 0]:.3f}" for k in frames],
        "output/sweep4/B_mode_switch.gif", "Sweep 4B: a different pose on return to p2 = 5")
