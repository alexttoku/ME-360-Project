# Verified results for the ME 360 group

Working notes for the [editable draft](ME360_Final_Report_Draft.md). The linked figures and CSVs come from the current scripts. The draft still shows the original PDF figures. Use the links here when revising it.

## II · Method details to check

- Python 3.14.7, NumPy 2.5.5, Matplotlib 3.11.2. Git tracks source changes and uv manages dependencies. No SciPy root finder.
- Baseline anchors (0, 0), (5, 0), (0, 6). Platform sides 3, 3√2, 3. Interior angle π/4. Struts (5, 5, 3). Use consistent length units. Angles below are radians.
- 20,001 angular samples, spacing ≈ 0.000314 rad. An exact zero or a change of sign identifies a candidate. A sign change guarantees at least one root for this continuous function. Close pairs or a tangent root may go undetected.
- Bisection stops at half-width ≤ 10⁻¹² rad, normally 28 halvings. Recalculate all lengths and take the largest absolute difference. Above 10⁻¹⁰ length units, refine the angle again to 10⁻¹⁶ rad or floating-point precision. Stop on any nonfinite error or error above 10⁻⁸. Skip division when the magnitude of D is below 10⁻¹⁰.
- A separate bisection on each input parameter narrows a detected count change to an interval at most 10⁻⁶ wide. Treat printed endpoints as estimates. Counts refer to the interiors of intervals.

## III.A · Sauer examples

| Case | Expected | Found | Largest length error |
| --- | ---: | ---: | ---: |
| Figure 1.15 | 2 | 2 | 5.2 × 10⁻¹³ |
| Baseline | 4 | 4 | 3.2 × 10⁻¹² |
| Baseline with p₂ = 7 | 6 | 6 | 8.1 × 10⁻¹² |

[All 12 poses and errors](../src/me_360_project/developement/Parameter%20Sweeps/output/textbook/poses.csv). Figure 1.15 gives (1, 2, −π/4) and (2, 1, π/4). Keep Sauer’s attribution on draft Figures 1 and 4. The second image below includes both panels for Figure 3.

![Draft Figure 2 replacement, two roots](../src/me_360_project/developement/Parameter%20Sweeps/output/textbook/two_pose_f_theta.png)

![Draft Figure 3 replacement, two platform configurations](../src/me_360_project/developement/Parameter%20Sweeps/output/textbook/two_pose_poses.png)

## III.B–D · Static sweeps

| Sweep | Input, range and increment | Samples | Detected transitions in order | Counts from left to right |
| --- | --- | ---: | --- | --- |
| [1](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep1/transitions.csv) | p₂ from 0.5 to 12 by 0.01 | 1,151 | 3.710531, 4.863724, 6.967344, 7.022340, 7.849087, 9.262383 | 0 → 2 → 4 → 6 → 4 → 2 → 0 |
| [2](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep2/transitions.csv) | x₁ from 0.25 to 10 by 0.01 | 976 | 1.003992, 2.971250, 3.026516, 5.186345, 8.692018 | 2 → 4 → 6 → 4 → 2 → 0, accounting for the exception below |
| [3](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep3/transitions.csv) | Scale from 0.2 to 2.0 by 0.005 | 361 | 0.300107, 0.313120, 0.659611, 1.549593, 1.835340 | 2 → 4 → 2 → 4 → 6 → 4 |

### Sweep 1 · Second strut

- Hold p₁ = 5 and p₃ = 3. The six-pose interval is approximately 0.055 wide and contains p₂ = 7.
- [Both grids](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep1/grid_check.csv) give 4, 6, 6, 6, 4 poses at p₂ = 6.967, 6.968, 7.000, 7.022, 7.023. This checks both edges at selected inputs. [Full scan](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep1/pose_count_vs_p2.csv).

![Draft Figure 5 replacement, count versus second strut length](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep1/pose_count_vs_p2.png)

### Sweep 2 · Anchor 2 moves along x

Anchor 3 stays at (0, 6). Baseline x₁ = 5 is about 0.1863 below the decrease from four to two detected poses. The [raw scan](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep2/pose_count_vs_x1.csv) shows a dip at 3. The two labeled changes near 2.999863 and 3.000136 are artifacts of the scan.

| x₁ | 20,001 angles | 400,001 angles | Additional evidence |
| ---: | ---: | ---: | --- |
| 2.9999 | 4 | 6 | Finer scan’s maximum length error ≈ 2.20 × 10⁻¹² |
| 3.0000 | 4 | 4 | Two additional positions at θ = 0 by circle intersection |
| 3.0001 | 4 | 6 | Finer scan’s maximum length error ≈ 5.31 × 10⁻¹² |

- At x₁ = 3 and θ = 0 the first two constraints coincide. The formula for position divides by zero. The remaining circles satisfy x² + y² = 25 and (x + 3)² + (y − 3)² = 9. Subtract to get y = x + 17/3.
- [The two intersections](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep2/zero_angle_poses.csv) are approximately (−4.94810, 0.71857) and (−0.71857, 4.94810). Both pass the length check within 9 × 10⁻¹⁶. Including these gives six verified poses at x₁ = 3. Two share one angle. A root count alone can therefore undercount poses.
- [Grid comparison](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep2/grid_check.csv). The separate circle check applies only to this geometry.

![Anchor sweep with the raw and corrected counts at three](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep2/pose_count_vs_x1.png)

### Sweep 3 · Uniform size change

- All sides scale together. The shape stays fixed. A step of 0.02 starting at 0.2 would jump from 0.300 to 0.320 and skip the narrow four-pose interval. The [0.005 scan](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep3/pose_count_vs_scale.csv) samples it at 0.305 and 0.310.
- [Both grids](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep3/grid_check.csv) give 2, 4, 4, 4, 2 poses at scale factors 0.300, 0.301, 0.305, 0.313 and 0.314. The wider six-pose interval includes 1.6.

![Count versus platform scale](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep3/pose_count_vs_scale.png)

## III.E · Sweep 4A, prescribed motion

- Start from baseline pose 2, approximately (−0.9147, 4.9156, −0.3310). Ellipse semiaxes 0.8 and 0.5. Angular excursion ±20°. One 10 s cycle, ω = 2π/10, 721 samples including both endpoints, 720 intervals at 0.5° of phase.
- [Tracking data](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep4/A_tracking.csv) show four candidates at each sample. Both trackers start from the known pose. Equation (11) describes only the angle. The predictor extrapolates x, y and θ together. Selection minimizes planar distance plus absolute wrapped angle difference, with equal numerical weights. This score depends on the length units.
- First nearest-pose deviation above 10⁻⁶ in the tracking score at 6.9444 s. Compare position and angle separately.

| Tracker | Largest position error | Largest angle error (rad) |
| --- | ---: | ---: |
| Nearest previous pose | 0.47639 | 0.38984 |
| Linear prediction | 6.72 × 10⁻¹² | 5.84 × 10⁻¹³ |

[Strut lengths](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep4/A_strut_lengths.png) · [Motion GIF](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep4/A_motion.gif)

![Draft Figure 6 replacement, trajectories of the corners](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep4/A_corner_paths.png)

![Angle tracking comparison](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep4/A_theta_tracking.png)

## III.E · Sweep 4B, estimated switching paths

Only p₂ changes in this experiment. The code reverses at the last successful sample when it finds no candidate or the nearest angle jumps by more than 0.2 rad. It then selects the nearest other branch there. Both step sizes return to lengths (5, 5, 3).

| Start → end | Reversals at step 0.002 | Reversals at step 0.001 | Largest final length error |
| --- | --- | --- | ---: |
| 1 → 2 | 7.022, 6.968, 7.848 | 7.022, 6.968, 7.849 | 6.14 × 10⁻¹³ |
| 2 → 1 | 7.848, 6.968, 7.022 | 7.849, 6.968, 7.022 | 7.49 × 10⁻¹³ |
| 3 → 4 | 9.262 | 9.262 | 7.89 × 10⁻¹³ |
| 4 → 3 | 9.262 | 9.262 | 3.23 × 10⁻¹² |

Largest distance from a Sweep 1 transition fell from 0.001087 to 0.000656. This tests the turn estimate against another calculation using the same solver. The code explicitly changes branches. These paths alone cannot establish continuous physical switching or prove that all switches require a singularity.

[Return checks](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep4/B_switches.csv) · [Reversals](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep4/B_reversals.csv) · [Switching GIF](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep4/B_mode_switch.gif)

![Estimated switching loops for the two pose pairs](../src/me_360_project/developement/Parameter%20Sweeps/output/sweep4/B_branches.png)

## III.F–V · Points for the group to evaluate

- Distinguish matching the three lengths from identifying the actual assembly mode. Which extra measurement could disambiguate the initial pose?
- Distinguish angular grid resolution from parameter spacing. Sweep 2 illustrates the first limitation and Sweep 3 illustrates the second.
- Report the observed cases and limits of the method. Avoid claims of finding every root, proving every transition is a double root, or guaranteeing a unique starting configuration.
- When inserting new plots, renumber later figures and update cross-references. Verify citations and contributions, remove the disclaimer and placeholders, and check the course rules for declaring AI assistance.
