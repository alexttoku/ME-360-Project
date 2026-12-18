"""Run the textbook checks and all four sweeps with python run_all.py."""

from pathlib import Path
import subprocess
import sys

folder = Path(__file__).resolve().parent
scripts = [
    "textbook_check.py",
    "sweep1_p2.py",
    "sweep2_anchors.py",
    "sweep3_platform.py",
    "sweep4_actuation.py",  # Reads the transition table produced by Sweep 1.
]


def run_all(work_dir=folder):
    """Write results under work_dir/output, beside this runner by default."""
    for script in scripts:
        print("Running", script, flush=True)
        subprocess.run([sys.executable, "-B", folder / script], cwd=work_dir, check=True)

    print("All checks passed. Results are in", work_dir / "output")


if __name__ == "__main__":
    run_all()
