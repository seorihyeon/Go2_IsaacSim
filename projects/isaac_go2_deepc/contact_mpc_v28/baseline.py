"""Complete the zero-input comparison in the same scene as data collection."""

import os
import runpy
import sys
from pathlib import Path

if __name__ == "__main__":
    root = Path(__file__).resolve().parent
    sys.path.insert(0, str(root))
    import experiment

    os.environ["GO2_BATCH"] = "collect"
    experiment.CASES["zero"] = experiment.EVAL
    experiment.CASES["train"] = []
    experiment.CASES["hold"] = []
    runpy.run_path(str(root / "simulate.py"), run_name="__main__")
