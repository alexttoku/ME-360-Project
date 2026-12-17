# Parameter Sweeps

Four parameter sweeps for the planar Stewart platform, written in the same style as the ME 360 lectures and homework: plain functions, NumPy arrays, the Lecture 10 bisection method, and Matplotlib plots.

> **AI-use note for the report:** This code was written with Claude (Anthropic) in November 2026. Declare that in the report the way the syllabus requires. The numbers below are measured results; the report text itself has to be written by the group.

## Scope (descoped version, matches Report Draft 3)

| Sweep | What changes | What stays fixed |
|---|---|---|
| 1 | strut length p2 | everything else at Sauer's four-pose values |
| 2 | anchor 2 position x1 (along the x-axis) | anchor 3 at (0, 6), platform, struts (5, 5, 3) |
| 3 | platform size: L1, L2, L3 all × s | γ = π/4, anchors, struts (5, 5, 3) |
| 4 | all three struts move together (prescribed platform motion), plus switching between poses | Sauer's four-pose geometry |

Dropped from the original plan: the 2-D anchor 3 map, the γ sweep, and the workspace / strut-limit plots.

## How to run

Open a terminal in this folder and run:

```bash
python textbook_check.py      # Sauer's 2-, 4- and 6-pose examples + figures (1 s)
python sweep1_p2.py           # ~10 s
python sweep2_anchors.py      # ~10 s
python sweep3_platform.py     # ~5 s
python sweep4_actuation.py    # ~2 min
```

You need numpy and matplotlib (`uv run python ...` also works from the repo). Each script prints its results and saves CSVs and figures into `output/`.

## Files

| File | What it is |
|---|---|
| `stewart.py` | `f(theta)` and `get_xy` (Sauer eq. 1.39 to 1.40), `strut_lengths` (inverse kinematics), `bisection` (Lecture 10), `find_poses` (finds every pose), plotting. |
| `textbook_check.py` | Reproduces the 2-pose (Fig. 1.15), 4-pose and 6-pose examples and saves f(θ) and pose figures to `output/textbook/`. |
| `sweep1_p2.py` | Sweep 1: strut length p2. |
| `sweep2_anchors.py` | Sweep 2: anchor 2 position x1. |
| `sweep3_platform.py` | Sweep 3: platform size s. |
| `sweep4_actuation.py` | Sweep 4: prescribed motion with pose tracking, switching between poses, animations. |

**How `find_poses` works:**
1. Evaluate f(θ) at 20,001 points on [−π, π] (spacing 3.1×10⁻⁴ rad).
2. Keep every interval where f changes sign.
3. Refine each one with bisection until the half-interval is ≤ 10⁻¹². That takes 28 iterations per root.
4. Compute x = N1/D and y = N2/D. Poses with |D| < 10⁻¹⁰ (a singular configuration) are skipped.

**Finding transitions:** each sweep uses bisection on the *parameter* (p2, x1 or s): keep the half of the interval where the pose count changes, until the interval is narrower than 10⁻⁶.

**Baseline** (Sauer, Reality Check 1, step 4): anchors (0,0), (5,0), (0,6); L1 = L3 = 3, L2 = 3√2, γ = π/4; struts (5, 5, 3), which gives 4 poses.

## Results

### Textbook check

| Example | Poses expected | Found | Largest strut-length error |
|---|---|---|---|
| 2-pose (Fig. 1.15) | 2 (θ = ±π/4) | 2: θ = −0.7854 at (1, 2), θ = 0.7854 at (2, 1) | 5.2×10⁻¹³ |
| 4-pose (5, 5, 3) | 4 | 4 | 3.2×10⁻¹² |
| 6-pose (5, 7, 3) | 6 | 6 | 8.1×10⁻¹² |

### Sweep 1: p2 from 0.5 to 12, step 0.01 (p1 = 5, p3 = 3)

| p2 range | poses |
|---|---|
| below 3.7105 | 0 |
| 3.7105 – 4.8637 | 2 |
| 4.8637 – 6.9673 | 4 |
| 6.9673 – 7.0223 | 6 |
| 7.0223 – 7.8491 | 4 |
| 7.8491 – 9.2624 | 2 |
| above 9.2624 | 0 |

### Sweep 2: x1 from 0.25 to 10, step 0.01

| x1 range | poses |
|---|---|
| below 1.0040 | 2 |
| 1.0040 – 2.9713 | 4 |
| 2.9713 – 3.0265 | 6 (narrow window) |
| 3.0265 – 5.1863 | 4 |
| 5.1863 – 8.6920 | 2 |
| above 8.6920 | 0 |

- Sauer's x1 = 5 is 0.19 below the 4 → 2 transition.
- **Solver artifact:** within ±0.00014 of x1 = 3 the solver reports 4 poses instead of 6. Two roots there are about 0.0001 rad apart, which is less than the grid spacing (0.0003 rad), so the scan misses the pair. A 100× finer grid finds all 6. Exactly at x1 = 3, D = 0 at θ = 0, a singular configuration. This is a real example of the "two roots in one grid cell" limitation.

### Sweep 3: scale s from 0.2 to 2.0, step 0.005 (γ = π/4)

| s range | poses |
|---|---|
| below 0.3001 | 2 |
| 0.3001 – 0.3131 | 4 (narrow window, confirmed with a 20× finer grid) |
| 0.3131 – 0.6596 | 2 |
| 0.6596 – 1.5496 | 4 |
| 1.5496 – 1.8353 | 6 |
| 1.8353 – 2.0 | 4 |

### Sweep 4: simultaneous actuation

**Part A, prescribed motion.** Start at four-pose solution 2, (x₀, y₀, θ₀) = (−0.9147, 4.9156, −0.3310). One cycle, T = 10 s (ω = 2π/10 = 0.628 rad/s), 721 steps (0.5° of phase each):
- x = x₀ + 0.8 sin ωt
- y = y₀ + 0.5(1 − cos ωt)
- θ = θ₀ + (π/9) sin ωt

Strut lengths come from inverse kinematics, then only those lengths are given to the forward solver.

| Tracking rule | Result |
|---|---|
| Predictor, θ_pred = 2θ_(k−1) − θ_(k−2) (closest pose to the prediction) | follows the motion; largest θ error 5.8×10⁻¹³ rad, largest pose error 7.3×10⁻¹² |
| Naive, closest pose to the previous step | jumps to a different pose at t = 6.94 s (largest error 0.87) |

There are 4 poses at every step, so there's no singularity on this path. The naive rule fails because two poses pass very close to each other.

**Part B, switching poses** (p2 changed in steps of 0.002; turn around when the tracked pose merges with another):

| Start pose | Singular points passed (p2) | Ends in pose (struts back at 5, 5, 3) |
|---|---|---|
| 1 | 7.022, 6.968, 7.848 | 2 |
| 2 | 7.848, 6.968, 7.022 | 1 |
| 3 | 9.262 | 4 |
| 4 | 9.262 | 3 |

The singular points are the Sweep 1 transitions. Strut motion can move the platform to a different pose, but only by going through a singular configuration.

## Figures

| Report figure | File |
|---|---|
| Two-pose f(θ) with roots | `output/textbook/two_pose_f_theta.png` |
| Two-pose solver poses | `output/textbook/two_pose_poses.png` |
| (also 4- and 6-pose) | `output/textbook/four_pose_*.png`, `six_pose_*.png` |
| Poses vs p2 | `output/sweep1/pose_count_vs_p2.png` |
| Poses vs x1 | `output/sweep2/pose_count_vs_x1.png` |
| f(θ) for x1 = 2, 3.01, 5, 7 | `output/sweep2/f_theta_examples.png` |
| Poses vs s | `output/sweep3/pose_count_vs_scale.png` |
| f(θ) for s = 0.5, 1, 1.6 | `output/sweep3/f_theta_examples.png` |
| Corner trajectories | `output/sweep4/A_corner_paths.png` |
| θ tracking (naive vs predictor) | `output/sweep4/A_theta_tracking.png` |
| Strut lengths vs time | `output/sweep4/A_strut_lengths.png` |
| Pose switching paths | `output/sweep4/B_branches.png` |
| Animations | `output/sweep4/A_motion.gif`, `B_mode_switch.gif` |

## Limitations (for the Discussion section)

1. A double root (f touches zero without crossing) has no sign change and is not detected.
2. Two roots closer than the grid spacing can be missed. This actually happened near x1 = 3 (Sweep 2).
3. The parameter step can skip narrow windows. The windows near x1 = 3 and s = 0.3 only appear with steps of 0.01 and 0.005.
4. Poses with D ≈ 0 are skipped.
5. Nearest-pose tracking can jump to a different pose. The predictor fixes this for the test motion.
