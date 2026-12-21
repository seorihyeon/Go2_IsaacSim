"""Run offline checks in separate interpreters for version-local imports."""

from pathlib import Path
import subprocess
import sys


EXPERIMENTS = Path(__file__).resolve().parent / "projects" / "isaac_go2_deepc"


def main():
    # Versions share module names such as landing, audit and test_landing.
    suites = sorted({path.parent for path in EXPERIMENTS.glob("*/test_*.py")})
    if not suites:
        raise SystemExit(f"No offline tests found under {EXPERIMENTS}")

    for folder in suites:
        print(f"\n{folder.name}", flush=True)
        python = [sys.executable, "-B", "-E", "-X", "utf8"]
        if folder.name.startswith("navigation_"):
            # These are executable assertion scripts, not unittest cases.
            for script in sorted(folder.glob("test_*.py")):
                subprocess.run([*python, script.name], cwd=folder, check=True)
        else:
            subprocess.run([*python, "-m", "unittest", "discover"], cwd=folder, check=True)
    print(f"\nAll {len(suites)} experiment suites passed.")


if __name__ == "__main__":
    main()
