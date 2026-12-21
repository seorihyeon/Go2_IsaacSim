"""Summarize first matched interventions. Control is v32, before response of both loops."""
import csv
import numpy as np
from audit import ROOT, score


def read(name):
    with (ROOT/name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def matched(rows):
    for h in sorted({int(r["cm"]) for r in rows})+["10-12"]:
        subset = [r for r in rows if (10<=int(r["cm"])<=12 if h=="10-12" else int(r["cm"])==h)]
        valid = [r for r in subset if r["original_ms"] and r["delay_ms"]]
        if not valid:
            continue
        def series(field):
            return np.array([float(r[field]) for r in valid])
        delta_z = series("delay_bottom_cm")-series("original_bottom_cm")
        delta_t = series("delay_ms")-series("original_ms")
        delta_fx = series("delay_peak_N")-series("original_peak_N")
        yield dict(cm=h,pairs=len(subset),both_reached=len(valid),
                   mean_body_dx_cm=series("body_x_delta_cm").mean(),
                   mean_projected_dz_cm=series("projected_z_delta_cm").mean(),
                   mean_same_clock_cm=series("same_clock_cm").mean(),
                   mean_later_cm=series("later_cm").mean(),
                   descending_before=int(sum(series("descending_before"))),
                   descending_after=int(sum(series("descending_after"))),
                   median_dt_ms=np.median(delta_t),min_dt_ms=delta_t.min(),max_dt_ms=delta_t.max(),
                   higher=int(sum(delta_z>0)),lower=int(sum(delta_z<0)),
                   median_dz_cm=np.median(delta_z),min_dz_cm=delta_z.min(),max_dz_cm=delta_z.max(),
                   median_dfx_N=np.median(delta_fx),
                   original_clear=int(sum(series("original_bottom_cm")>=series("cm"))),
                   delayed_clear=int(sum(series("delay_bottom_cm")>=series("cm"))),
                   original_pass=int(sum(series("original_straight"))),
                   delayed_pass=int(sum(series("delay_straight"))),
                   conservative_predictions=int(np.sum((series("original_bottom_cm")>=series("cm"))
                                                        & (series("predicted_bottom_cm")<series("cm")))))


if __name__ == "__main__":
    score.write(ROOT/"paired_summary.csv", list(matched(read("pairs.csv"))))
