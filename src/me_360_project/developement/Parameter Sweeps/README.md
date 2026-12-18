# Running and understanding the experiments

The main question is how many poses fit the same three strut lengths. A pose is the list `[x, y, theta]`. The first two numbers locate the first corner of the platform. The last gives its angle in radians. Use the same unit of length throughout.

## First run

From the repository root, run `uv run --locked python run_all.py`. For a shorter session, change into this folder and run one script at a time.

```powershell
Set-Location "src/me_360_project/developement/Parameter Sweeps"
uv run --locked python textbook_check.py
uv run --locked python sweep1_p2.py
uv run --locked python sweep2_anchors.py
uv run --locked python sweep3_platform.py
uv run --locked python sweep4_actuation.py
```

When running just Sweep 4, keep the Sweep 1 transition CSV in place. The switching check uses it. All scripts write into the current folder’s `output` directory.

## Try a single calculation

From this folder, start `uv run --locked python`. Paste the following lines, then press Enter twice.

```python
from stewart import base_geometry, find_poses, strut_error

geometry = base_geometry()
lengths = [5, 5, 3]
poses = find_poses(lengths, geometry)
print(len(poses))
for pose in poses:
    print(pose, strut_error(pose, lengths, geometry))
```

Expect four poses. Change the middle length to 7 and repeat the last four lines starting at `lengths`. Expect six. This is a quick way to explore different inputs without changing the report files. Enter `exit()` to leave Python.

## Follow the calculation

1. In `stewart.py`, read `base_geometry`, `corners` and `strut_lengths` first. These calculate the shape and the lengths needed for a known pose.
2. `f_terms` and `f` turn the forward problem into one equation in the angle. `find_poses` checks 20,001 angles between −π and π. It looks for exact zeros and changes of sign. It counts the shared endpoint only once.
3. `bisection` halves each bracket until the half-width is at most 1e−12 radians. Dividing the two numerators by the determinant D gives x and y. If the magnitude of D is below 1e−10, the solver skips the division.
4. `strut_error` recomputes all three lengths. Above 1e−10 length units the solver tries a tighter angular tolerance of 1e−16 radians, stopping at machine precision if necessary. An error above 1e−8 or a nonfinite error stops the run. The 1e−8 limit is a numerical acceptance threshold for this geometry.
5. In Sweeps 1–3, a second bisection varies the **input parameter** until the interval containing a detected change is at most 1e−6 wide. This cannot recover an undetected pair of roots.

## Reading the files

| Script | What to inspect |
| --- | --- |
| `textbook_check.py` | Two, four and six poses. The first example also checks the angles against ±π/4. |
| `sweep1_p2.py` | Change only the second strut. Read `output/sweep1/transitions.csv` for the six boundaries. |
| `sweep2_anchors.py` | Move anchor 2 along x. The raw count at 3 is four. Two more positions at zero angle appear in `zero_angle_poses.csv`. The circle calculation applies only to this example. |
| `sweep3_platform.py` | Multiply all three sides by the same factor. The angle stays fixed. |
| `grid_check.py` | Shared function called by Sweeps 1–3. Compares the regular grid with 400,001 angles at selected inputs. |
| `sweep4_actuation.py` | Part A compares two pose trackers. Part B uses the same precomputed poses with steps of 0.002 and 0.001. Look at `A_tracking.csv`, `B_switches.csv` and `B_reversals.csv` alongside the animations. |

In each verification CSV, `verified` counts returned poses across solver calls, including repeated inputs. `refined` counts tighter bisections and `skipped_D` counts skipped divisions. The remaining columns give the worst error and its inputs. The main Sweep 1–3 summaries include the parameter scan and transition searches. Separate `grid_check.csv` files record the resolution tests.

Use the [results notes](../../../../REPORT/Verified_Results.md) for limits on interpretation. The checks target the supplied experiments. Changing the geometry or sweep ranges may change expected counts and require new checks.
