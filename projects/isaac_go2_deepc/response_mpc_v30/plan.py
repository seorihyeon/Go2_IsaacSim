"""Single-riser ascent grid, commands and trial IDs compatible with v26 and v28."""

from pathlib import Path

ROOT = Path(__file__).resolve().parent
V28 = ROOT.parent / "contact_mpc_v28"
V29 = ROOT.parent / "paired_response_v29"
DISTS = (92, 96, 100, 104, 108)
HEIGHTS = (0, 10, 11, 7, 8, 9, 12, 1, 2, 3, 4, 5, 6, 13, 14, 15)
MAX_H = max(HEIGHTS)
MODES = ("classic", "response")
START = 600
DTICKS = 4


def trial_path(mode, h, d):
    return ROOT / mode / "raw" / f"up_{h:02}_50_{d:03}_+00.npz"
