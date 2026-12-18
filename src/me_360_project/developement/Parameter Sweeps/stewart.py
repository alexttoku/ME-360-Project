# ME 360 Final Project - Planar Stewart Platform
# Basic functions used by all four parameter sweeps.
#
# Notation follows Sauer, Reality Check 1:
#   anchors at (0, 0), (x1, 0), (x2, y2)
#   platform triangle with sides L1, L2, L3 and angle gamma
#   strut lengths p1, p2, p3
#   platform pose (x, y, theta): (x, y) is the corner attached to strut 1
#
# The geometry is stored in a dictionary called geo, for example
#   geo = {'x1': 5, 'x2': 0, 'y2': 6, 'L1': 3, 'L2': 3*np.sqrt(2), 'L3': 3, 'gamma': np.pi/4}

import csv
import numpy as np
import matplotlib.pyplot as plt


# Sauer's four-pose example (Reality Check 1, step 4). Every sweep starts from this.
def base_geometry():
    return {'x1': 5.0, 'x2': 0.0, 'y2': 6.0,
            'L1': 3.0, 'L2': 3*np.sqrt(2), 'L3': 3.0, 'gamma': np.pi/4}


# ---------------------------------------------------------------------------
# Forward kinematics: f(theta) from Sauer eq. (1.39)-(1.40)
# theta can be a single number or a numpy array (so we can plot f easily).
# ---------------------------------------------------------------------------
def f_terms(theta, p, geo):
    p1, p2, p3 = p
    A2 = geo['L3']*np.cos(theta) - geo['x1']
    B2 = geo['L3']*np.sin(theta)
    A3 = geo['L2']*np.cos(theta + geo['gamma']) - geo['x2']
    B3 = geo['L2']*np.sin(theta + geo['gamma']) - geo['y2']

    N1 = B3*(p2**2 - p1**2 - A2**2 - B2**2) - B2*(p3**2 - p1**2 - A3**2 - B3**2)
    N2 = -A3*(p2**2 - p1**2 - A2**2 - B2**2) + A2*(p3**2 - p1**2 - A3**2 - B3**2)
    D = 2*(A2*B3 - B2*A3)
    return N1, N2, D


def f(theta, p, geo):
    N1, N2, D = f_terms(theta, p, geo)
    return N1**2 + N2**2 - p[0]**2 * D**2


def get_xy(theta, p, geo):
    N1, N2, D = f_terms(theta, p, geo)
    return N1/D, N2/D


# ---------------------------------------------------------------------------
# Inverse kinematics: strut lengths for a given pose (Sauer eq. 1.38)
# ---------------------------------------------------------------------------
def corners(x, y, theta, geo):
    u = [x, x + geo['L3']*np.cos(theta), x + geo['L2']*np.cos(theta + geo['gamma'])]
    v = [y, y + geo['L3']*np.sin(theta), y + geo['L2']*np.sin(theta + geo['gamma'])]
    return u, v


def strut_lengths(x, y, theta, geo):
    u, v = corners(x, y, theta, geo)
    p1 = np.sqrt(u[0]**2 + v[0]**2)
    p2 = np.sqrt((u[1] - geo['x1'])**2 + v[1]**2)
    p3 = np.sqrt((u[2] - geo['x2'])**2 + (v[2] - geo['y2'])**2)
    return np.array([p1, p2, p3])


# ---------------------------------------------------------------------------
# Bisection method (same as Lecture 10 / HW3)
# ---------------------------------------------------------------------------
def bisection(func, a, b, tol=1e-12):
    fa = func(a)
    fb = func(b)
    if fa == 0:
        return a
    if fb == 0:
        return b
    if fa * fb > 0:
        raise ValueError("Bisection needs a sign change.")
    while (b - a) / 2 > tol:
        c = (a + b) / 2
        fc = func(c)
        if fc == 0 or c == a or c == b:
            return c
        if fa * fc < 0:
            b = c
        else:
            a = c
            fa = fc
    return (a + b) / 2


# Errors are absolute differences in the same length units as the inputs.
LENGTH_TOL = 1e-8


def strut_error(pose, p, geo):
    x, y, theta = pose
    lengths = strut_lengths(x, y, theta, geo)
    return np.max(abs(lengths - p))


def new_checks():
    """Keep one short verification summary for each experiment."""
    return dict(verified=0, skipped_D=0, refined=0, max_error=0.0,
                p1=None, p2=None, p3=None, x1=None, L3=None, theta=None)


def save_checks(filename, checks):
    with open(filename, 'w', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=checks.keys())
        writer.writeheader()
        writer.writerow(checks)
    print(filename, checks['verified'], "verified,", checks['skipped_D'],
          "skipped, max length error =", format(checks['max_error'], '.3g'))


def find_poses(p, geo, n=20001, checks=None):
    """Find and verify poses. A sign scan can miss touching or very close roots."""
    theta = np.linspace(-np.pi, np.pi, n)
    # An odd grid includes zero. Set it exactly to avoid roundoff at the center.
    if n % 2 == 1:
        theta[n // 2] = 0.0
    values = f(theta, p, geo)

    # Compare neighboring samples. Exclude the last endpoint (+pi equals -pi).
    left = values[:-1]
    right = values[1:]
    brackets = np.flatnonzero((left == 0) | (left * right < 0))

    def equation(angle):
        return f(angle, p, geo)

    poses = []
    for i in brackets:
        a, b = theta[i], theta[i + 1]
        root = bisection(equation, a, b)
        N1, N2, D = f_terms(root, p, geo)
        if abs(D) < 1e-10:
            # These two equations cannot determine x and y by division.
            if checks is not None:
                checks['skipped_D'] += 1
            else:
                print("Skipped near-zero D at angle", root)
            continue

        pose = [N1 / D, N2 / D, root]
        error = strut_error(pose, p, geo)
        # Division by a small D can magnify even a tiny angular error.
        if error > 1e-10:  # refine early, before the 1e-8 acceptance limit
            if checks is not None:
                checks['refined'] += 1
            root = bisection(equation, a, b, tol=1e-16)
            N1, N2, D = f_terms(root, p, geo)
            if abs(D) < 1e-10:
                raise ValueError(f"Cannot recover position at theta={root}, p={p}")
            pose = [N1 / D, N2 / D, root]
            error = strut_error(pose, p, geo)

        if not np.isfinite(error) or error > LENGTH_TOL:
            raise ValueError(f"Strut error {error} at theta={root}, p={p}, geometry={geo}")
        poses.append(pose)
        if checks is not None:
            checks['verified'] += 1
            if error > checks['max_error'] or checks['verified'] == 1:
                checks.update(max_error=error, p1=p[0], p2=p[1], p3=p[2],
                              x1=geo['x1'], L3=geo['L3'], theta=root)
    return poses


# ---------------------------------------------------------------------------
# Plotting
# ---------------------------------------------------------------------------
def plot_platform(x, y, theta, geo, ax=None, title=None):
    if ax is None:
        ax = plt.gca()
    u, v = corners(x, y, theta, geo)
    anchors_x = [0, geo['x1'], geo['x2']]
    anchors_y = [0, 0, geo['y2']]
    ax.plot([u[0], u[1], u[2], u[0]], [v[0], v[1], v[2], v[0]], 'r', linewidth=2)  # platform
    for i in range(3):
        ax.plot([anchors_x[i], u[i]], [anchors_y[i], v[i]], 'b', linewidth=1.5)    # struts
    ax.plot(anchors_x, anchors_y, 'bo')                                              # anchors
    ax.plot(u, v, 'ro')
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)
    if title is not None:
        ax.set_title(title, fontsize=10)


def plot_all_poses(poses, geo, p, filename, title):
    n = len(poses)
    cols = min(n, 3)
    rows = int(np.ceil(n/cols))
    fig, axes = plt.subplots(rows, cols, figsize=(4.2*cols, 4.2*rows), squeeze=False)
    for ax in axes.flat:
        ax.set_visible(False)
    for k in range(n):
        x, y, th = poses[k]
        error = strut_error(poses[k], p, geo)
        ax = axes.flat[k]
        ax.set_visible(True)
        plot_platform(x, y, th, geo, ax,
                      f"pose {k+1}: theta = {th:.3f}\nstrut error = {error:.1e}")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(filename, dpi=150)
    plt.close(fig)
