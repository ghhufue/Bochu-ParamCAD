"""Default output location shared by the validation commands."""

from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
RUNS_ROOT = ROOT / "validation" / "results" / "boundary_fitting" / "runs"


def new_run_directory():
    return RUNS_ROOT / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
