# ME 360 development plan for the planar Stewart platform

**Status on `final-report-code`** — All five scripts ran successfully. [Verified results and figures](REPORT/Verified_Results.md) provides tables, CSVs, plots and interpretation notes for the group. The [editable draft](REPORT/ME360_Final_Report_Draft.md) retains its original text and figures. The writing and submission checklist remains with the group.

## 1. Scope and current results

The project studies how strut length, anchor position, and platform size affect the number of possible poses, then tests how to track a moving platform when several poses fit the same strut lengths.

Use [Parameter Sweeps](src/me_360_project/developement/Parameter%20Sweeps/) for the scripts and [its output directory](src/me_360_project/developement/Parameter%20Sweeps/output/) for results. All paths below are relative to that script directory.

**Baseline geometry** — Sauer’s four-pose example uses anchors `(0, 0)`, `(5, 0)`, and `(0, 6)`, side lengths `L1 = L3 = 3` and `L2 = 3√2`, angle `γ = π/4`, and strut lengths `(5, 5, 3)`. Sweeps 1–3 change one parameter at a time.

| Report section and owner | Implementation | Evidence available |
| --- | --- | --- |
| II and III.A · Winry | `stewart.py` scans 20,001 angles over `[−π, π]`, refines sign changes by bisection to a half-width of `1e−12` rad, and skips poses when `abs(D) < 1e−10`. | `textbook_check.py` reproduced 2, 4, and 6 poses. Maximum absolute strut errors were `5.2e−13`, `3.2e−12`, and `8.1e−12`, respectively. |
| III.B · Brytnee | `sweep1_p2.py` varies `p2` from 0.5 to 12 by 0.01. | 1,151 samples. Six detected transitions near 3.711, 4.864, 6.967, 7.022, 7.849, and 9.262. |
| III.C · Kate | `sweep2_anchors.py` varies `x1` from 0.25 to 10 by 0.01. Anchor 3 stays at `(0, 6)`. | 976 samples. A narrow six-pose region lies near `x1 = 2.9713–3.0265`. Counts near 3 need special handling. |
| III.D · Taylor | `sweep3_platform.py` scales all three sides by `s` from 0.2 to 2.0 by 0.005, keeping `γ = π/4`. | 361 samples. Four poses appear near `s = 0.3001–0.3131` and six near `s = 1.5496–1.8353`. |
| III.E · Alex, Sweep 4A | `sweep4_actuation.py` starts from pose 2, follows the ellipse and ±20° rotation in Eq. (9), and samples a 10 s cycle at 721 points (720 intervals). | Four poses at every sample. Maximum predictor angle error was `5.84e−13` rad. Nearest-previous-pose tracking switched branches at 6.94 s. |
| III.E · Alex, Sweep 4B | The same script varies only `p2` in steps of 0.002, reverses near a suspected merger, and follows another branch back to `p2 = 5`. | Branch plot and animation exist. The recorded start/end pairs are 1 ↔ 2 and 3 ↔ 4. Reversals are numerical estimates. |

The current scope excludes a Brent comparison, a two-dimensional anchor map, a separate angle sweep, and workspace maps. Real strut limits and a 3D platform remain future work.

## 2. Coding and verification complete

- [x] **Winry · Solver.** Every returned pose passes the three-length inverse check. The solver refines again if the maximum error exceeds 1e−10 and stops on nonfinite errors or errors above 1e−8 length units. The textbook script checks counts, angles and length errors.
- [x] **Brytnee · Sweep 1.** Both angular grids gave counts of 4, 6, 6, 6 and 4 at the five test lengths around the six-pose interval.
- [x] **Kate · Sweep 2.** The finer scan found six poses at 2.9999 and 3.0001. At exactly 3, the division formula missed two positions at zero angle. Both were recovered by circle intersection and verified separately. The plot and transitions identify the scan artifact.
- [x] **Taylor · Sweep 3.** Both grids gave counts of 2, 4, 4, 4 and 2 across the narrow four-pose interval.
- [x] **Alex · Sweep 4.** Saved all 721 tracking samples. Steps of 0.002 and 0.001 returned the same four start/end pairs. All 16 reversal estimates fell within one step of the corresponding Sweep 1 transition.
- [x] **Reproducibility.** Ran the full project with NumPy and Matplotlib as the only direct dependencies. All 2,488 static sample counts and all original transition estimates matched the previous run. Inspected the report plots and sampled frames from both GIFs.

### Verification summary

Each verification CSV records the worst error and its inputs. Counts include repeated solver calls during transition searches. Separate grid comparisons and the two circle solutions are in the [group notes](REPORT/Verified_Results.md).

| Experiment | Verified poses across calls | Skipped divisions | Tighter bisections | Largest length error |
| --- | ---: | ---: | ---: | ---: |
| Textbook | 12 | 0 | 0 | 8.07e−12 |
| Sweep 1 | 1,980 | 0 | 0 | 1.03e−11 |
| Sweep 2 | 2,936 | 1 | 61 | 9.90e−11 |
| Sweep 3 | 1,632 | 0 | 8 | 7.37e−11 |
| Sweep 4A | 2,888 | 0 | 0 | 6.53e−12 |
| Sweep 4B | 16,054 | 0 | 0 | 1.05e−11 |

## 3. Group writing checklist

- [ ] **Abstract and Sections I–II.** Remove the draft disclaimer. Describe anchor 2 motion and uniform scaling. Record the Python version used for the final run and name the two direct dependencies, NumPy and Matplotlib. Explain the angular grid, bisection tolerance, and skipped poses.
- [ ] **Sections III.A–D.** Replace the Sweep 2 and 3 placeholders with the measured intervals, plots, and design implications. Distinguish numerical count changes from confirmed physical mode mergers.
- [ ] **Section III.E.** Explain that Eq. (11) shows the angular component of a prediction in `(x, y, θ)`. The tracker compares position distance plus wrapped angular difference. Contrast the two tracking rules, then describe the separate `p2` switching experiment.
- [ ] **Figures.** Update the following plots from the final run. Keep the source attribution for the platform diagram and textbook comparison in Figures 1 and 4.

| Draft location | File under `output/` |
| --- | --- |
| Figures 2 and 3 | `textbook/two_pose_f_theta.png` and `textbook/two_pose_poses.png` |
| Figure 5 | `sweep1/pose_count_vs_p2.png` |
| Sweeps 2 and 3 | `sweep2/pose_count_vs_x1.png` and `sweep3/pose_count_vs_scale.png` |
| Figure 6 and tracking comparison | `sweep4/A_corner_paths.png` and `sweep4/A_theta_tracking.png` |
| Switching paths | `sweep4/B_branches.png` |

- [ ] **Sections III.F–V.** Explain how multiple poses affect control and why the scan can miss tangent or closely spaced roots. Limit conclusions to the tested paths and remove claims that the solver finds every pose or that switching always requires a singularity.
- [ ] **Submission.** Check figure numbering, citations, contributions, and the course AI-use declaration against the [final report guidance](Context/Final%20Report%20Guidance.md). Remove all drafting notes and review the final IEEE PDF.

## 4. Reproduce the results

Run the following command from the repository root to refresh the [results](src/me_360_project/developement/Parameter%20Sweeps/output/) used by the report. The [script guide](CODE%20SUBMISSION/README.md) describes each Python file and how to run the submission independently.

```powershell
uv run --locked python run_all.py
```
