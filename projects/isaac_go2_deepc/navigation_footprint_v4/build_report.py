"""Entry point for the footprint comparison report."""
from pathlib import Path
import runpy
runpy.run_path(str(Path(__file__).resolve().parent/"build_comparison_report.py"),run_name="__main__")
