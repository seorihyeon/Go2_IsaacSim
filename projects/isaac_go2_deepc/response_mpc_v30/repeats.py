"""Repeat results are separate from the paired 80-case comparison."""

from bench import write, check_one, score
from plan import MODES, ROOT, trial_path
import numpy as np


def run():
    rows = []
    for h in (7, 8, 9, 10, 11):
        for m in MODES:
            p = trial_path(m, h, 108)
            r = ROOT / "repeat" / p.relative_to(ROOT)
            old = score.score(p)
            new = check_one(r, m, h, 108)
            with np.load(p) as a, np.load(r) as b:
                end = min(len(a["links"]), len(b["links"]))
                changed = np.flatnonzero((a["links"][:end] != b["links"][:end]).any((1, 2)))
            row = dict(
                mode=m,
                cm=h,
                start=108,
                original=old["status"],
                repeat=new["status"],
                original_ok=old["straight"],
                repeat_ok=new["straight"],
                original_tilt=old["tilt_max_deg"],
                repeat_tilt=new["tilt_max_deg"],
                first_diff_s=(int(changed[0]) - 399) * 0.005 if len(changed) else None,
            )
            rows.append(row)
            print(
                m,
                h,
                old["status"],
                new["status"],
                round(row["original_tilt"], 2),
                round(row["repeat_tilt"], 2),
            )
    write("repeat.csv", rows)


if __name__ == "__main__":
    run()
