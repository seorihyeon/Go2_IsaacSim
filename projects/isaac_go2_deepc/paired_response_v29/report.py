"""Self contained browser view of the paired responses."""

import csv, json
from design import ROOT
from summarize import raw


def build():
    kept = "cm start tick leg axis ms state Fz_N Fx_N mm local_gain world_gain force_gain B_gain pitch_gain vx_gain plus_local_mm minus_local_mm plus_Fz_N minus_Fz_N core switch".split()
    data = [[round(r[k], 6) if isinstance(r[k], float) else r[k] for k in kept] for r in raw()]
    with (ROOT / "prediction.csv").open(encoding="utf-8-sig") as f:
        comparisons = [r for r in csv.DictReader(f) if r["cm"] == "-1"]
    template = (ROOT / "template.html").read_text(encoding="utf8")
    (ROOT / "report.html").write_text(
        template.replace("@DATA@", json.dumps([kept, data, comparisons], separators=(",", ":"))),
        encoding="utf8",
    )


if __name__ == "__main__":
    build()
