"""New simulation process with only the three 108 cm placements, isolated from the height sweep."""

from prepare_swing import ROOT, runner

source = (
    runner().replace("import os, sys, json","import sys, json")
    .replace('profile = os.environ["SWING_PROFILE"]', 'profile = "box40"')
    .replace("out = ROOT / profile", 'out = ROOT / "recheck"')
)
start = source.index("    keys = {")
end = source.index('    print("BATCH"', start)
source = source[:start] + '    keys = [("up", h, 108) for h in (7, 8, 10)]\n' + source[end:]
(ROOT / "recheck_swing.py").write_text(source, encoding="utf-8")
