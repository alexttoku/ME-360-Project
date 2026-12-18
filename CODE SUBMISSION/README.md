# Planar Stewart Platform Parameter Sweeps

From this folder, run the following commands in a Python environment.

```sh
python -m pip install numpy matplotlib
python run_all.py
```

The runner prints `All checks passed` on success and saves tables, plots, and two animations in `output/`.
To run Sweep 4 separately, run Sweep 1 first to create `output/sweep1/transitions.csv`.

Tested with Python 3.14.7, NumPy 2.5.5, and Matplotlib 3.11.2.

## Python files

- [run_all.py](run_all.py) runs the textbook checks and all four sweeps in order, stopping if a check fails.
- [stewart.py](stewart.py) calculates strut lengths from a platform pose and finds, verifies, and plots possible poses for given strut lengths.
- [textbook_check.py](textbook_check.py) checks the solver against Sauer's textbook examples with two, four, and six poses.
- [grid_check.py](grid_check.py) compares pose counts and strut length errors at two angular resolutions to identify poses the coarser scan may miss.
- [sweep1_p2.py](sweep1_p2.py) varies the second strut's length (`p2`) to find where the number of possible poses changes.
- [sweep2_anchors.py](sweep2_anchors.py) counts poses as the second anchor moves along the x-axis and separately calculates two zero-angle poses at `x1 = 3`.
- [sweep3_platform.py](sweep3_platform.py) scales all three sides of the triangular platform by the same factor to see how platform size affects the pose count.
- [sweep4_actuation.py](sweep4_actuation.py) compares two methods for tracking platform motion and simulates how cycling the second strut's length can switch the platform to a different pose.
