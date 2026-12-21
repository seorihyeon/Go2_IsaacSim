"""Separate-process repeat at the 108 cm start. Shares the exact simulator entry point."""

from pathlib import Path
import sys, runpy

if __name__ == "__main__":
    root = Path(__file__).resolve().parent
    sys.path.insert(0, str(root))
    import plan

    # Only the trial grid and output location change. MAX_H remains 15.
    plan.HEIGHTS = (7, 8, 9, 10, 11)
    plan.DISTS = (108,)
    original = plan.trial_path

    def repeat_path(mode, h, d):
        return root / "repeat" / original(mode, h, d).relative_to(root)

    plan.trial_path = repeat_path
    runpy.run_path(str(root / "simulate.py"), run_name="__main__")
