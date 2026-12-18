"""Run from the project root with: uv run --locked python run_all.py"""

from pathlib import Path
from runpy import run_path

if __name__ == "__main__":
    root = Path(__file__).resolve().parent
    # Keep the report's existing output paths and the submission folder clean.
    work_dir = root / "src/me_360_project/developement/Parameter Sweeps"
    work_dir.mkdir(parents=True, exist_ok=True)
    runner = run_path(str(root / "CODE SUBMISSION" / "run_all.py"))
    runner["run_all"](work_dir)
