# ME 360 Final Project: Forward Kinematics of a Planar Stewart Platform

Code for the ME 360 (Fall 2026) final report. Everything the report describes is in
`src/me_360_project/developement/Parameter Sweeps/`:

- `stewart.py`: the solver (f(θ) from Sauer eq. 1.39 to 1.40, inverse kinematics, sign-change scan + bisection, plotting)
- `textbook_check.py`: validation against Sauer's 2-, 4- and 6-pose examples
- `sweep1_p2.py`: Sweep 1, strut length p2
- `sweep2_anchors.py`: Sweep 2, anchor 2 position x1
- `sweep3_platform.py`: Sweep 3, platform size
- `sweep4_actuation.py`: Sweep 4, simultaneous strut actuation, pose tracking and animations
- `output/`: every figure and CSV used in the report

That folder's `README.md` explains how to run each script and lists the results.

`Context/` holds the project guideline, report guidance, proposal and Sauer's problem statement.

Dependencies are in `pyproject.toml` (managed with uv).
