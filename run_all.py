"""Run from the project root with: uv run --locked python run_all.py"""

from pathlib import Path
import subprocess
import sys

# Run each script in its own folder so its plots and tables land in output/.
folder = Path(__file__).resolve().parent / "src/me_360_project/developement/Parameter Sweeps"
scripts = [
    "textbook_check.py",
    "sweep1_p2.py",
    "sweep2_anchors.py",
    "sweep3_platform.py",
    "sweep4_actuation.py",  # uses the transition table from Sweep 1
]

for script in scripts:
    print("Running", script, flush=True)
    subprocess.run([sys.executable, script], cwd=folder, check=True)

print("All checks passed. Results are in", folder / "output")
