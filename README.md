# ME 360 · Forward kinematics of a planar Stewart platform

Given three strut lengths, which positions and orientations can the platform take? Four experiments explore strut length, anchor position, platform size and motion.

## Code submission

[CODE SUBMISSION](CODE%20SUBMISSION/) contains the eight Python files and [setup instructions](CODE%20SUBMISSION/README.md). The folder runs independently with Python, NumPy and Matplotlib. The [final report](REPORT/ME360_Final_Report_IEEE.pdf) is separate.

## Run the project

From the repository root, with [uv](https://docs.astral.sh/uv/) installed, run

```powershell
uv run --locked python run_all.py
```

This sets up the project environment, checks Sauer’s examples and runs the four sweeps in order. It replaces the generated CSVs, plots and two GIFs under [output](src/me_360_project/developement/Parameter%20Sweeps/output/). The animations take the longest. The command stops on a failed check.

The only direct Python dependencies are NumPy and Matplotlib. Matplotlib installs Pillow for GIF output. Python’s built-in modules handle files, checks and running scripts.

## Where to start

- [Script guide](CODE%20SUBMISSION/README.md) describes each Python file and how to run the experiments without uv.
- [Verified results and figures](REPORT/Verified_Results.md) contains the numerical evidence for the group to use in the report.
- [Development plan](Development%20Plan.md) tracks completed checks and the group’s remaining writing tasks.
- [Editable report draft](REPORT/ME360_Final_Report_Draft.md) preserves the draft text and its original figures.
- [Course guidance](Context/Final%20Report%20Guidance.md) covers report formatting, sources and AI use.

The original project notes credit Claude with code assistance. OpenAI Codex assisted with verification, experiments, documentation and the report preparation materials. The group should describe actual use according to the syllabus.
