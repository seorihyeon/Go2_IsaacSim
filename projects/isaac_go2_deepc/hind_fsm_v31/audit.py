"""Re-score saved trials and check the observed input changes independently of landing.py."""
import sys, json, hashlib
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
V30 = ROOT.parent / "response_mpc_v30"
sys.path.insert(0, str(ROOT.parents[2] / "work" / "go2_unitree_v22"))
sys.path.insert(0, str(V30))
import score
import plan

HEIGHTS = range(10,16)
SHIFTS = range(7)


def path(cm,h,d,run="main"):
    return ROOT / run / str(cm) / plan.trial_path("response",h,d).name


def first(mask):
    i = np.flatnonzero(mask)
    return (i[0]-400)*.005 if len(i) else ""


def inspect(p):
    a = int(p.parent.name)
    r = score.score(p)
    h = r["cm"]
    b, feet, stop, _ = score.load(p)
    with np.load(p) as z:
        assert int(z["mode"]) == a and len(b) == stop + 300
        state, extra, force, above = z["stage"], z["advance_m"], z["step_force"], z["above"]
        delta = z["applied"] - z["u"]
        expected = np.zeros_like(delta)
        expected[:,[6,9]] = extra * 1000
        np.testing.assert_allclose(delta, expected, atol=1e-9, rtol=0)
        assert np.all((extra >= -1e-10) & (extra <= a*.01+1e-10))
        assert np.all(extra[stop+32:] == 0)
        assert np.all(np.diff(state) >= 0)
        assert not np.any(extra[state < 4])
        changed = np.any(extra > 0, axis=1)
        # Rebuild the gate from the geometry saved by the old scorer.
        xyz = feet[:stop-1]
        on = ((xyz[:,:,0] > .022) & (abs(xyz[:,:,2]-.022-h*.01)<=.015)
              & (force[1:stop,:,2] >= 5))
        on[:399] = False
        def confirmed(mask):
            return np.r_[np.zeros(4,bool), np.convolve(mask.astype(int),[1,1,1,1],"valid")==4]
        gate = confirmed(on[:,:2].all(axis=1))
        np.testing.assert_array_equal(np.maximum.accumulate(gate), state[:stop]>=3)
        first_touch = None
        for j in range(2):
            np.testing.assert_array_equal(np.maximum.accumulate(confirmed(on[:,2+j])),above[:stop,j])
            # At 80 ticks/cycle, RL wraps at 40 and RR at 0. Only central swing may change x.
            ticks = (np.arange(1,stop) + (40 if j==0 else 0)) % 80
            assert np.all(np.abs(np.diff(extra[:stop,j]))[(ticks < 59)|(ticks>71)] < 1e-12)
            # Independently check every completed endpoint against contact at lift-off.
            for lift in np.flatnonzero(ticks == 50)+1:
                if lift+21 < stop:
                    active = gate[:lift+1].any() and not above[lift,j]
                    want = a/100 if active else 0.
                    assert abs(extra[lift+21,j]-want) < 1e-10, (p,j,lift)
                    if active and lift+30 < stop and (first_touch is None or lift+30 < first_touch[0]):
                        first_touch = (lift+30,j+2)
        r.update(first_leg="",planned_s="",planned_x_cm="",planned_bottom_cm="")
        if first_touch:
            k,leg = first_touch
            r.update(first_leg="RL" if leg==2 else "RR",planned_s=(k-400)*.005,
                     planned_x_cm=100*feet[k-1,leg,0],planned_bottom_cm=100*(feet[k-1,leg,2]-.022))
        tilt = np.degrees(2*np.arcsin(np.minimum(1,np.linalg.norm(b[:,3:5],axis=1))))
        end = min(stop, int(np.argmax(tilt>=35))+1 if np.any(tilt>=35) else stop)
        fx = abs(force[400:end,2:,0])
        assert len(fx)
        rear = above[end-1]
        r.update(advance_cm=a,front_s=first(gate),start_change_s=first(changed),
                 peak_change_mm=1000*extra.max(),stage_end=int(state[-1]),
                 rear_before35=int(rear.sum()),left_before35=int(rear[0]),right_before35=int(rear[1]),
                 rear_peak_fx_N=fx.max(),rear_abs_fx_Ns=fx.sum()*.005,
                 both_margin_cm=(feet[399:end-1,2:,0].min(axis=1).max()-.022)*100,
                 reason=str(z["reason"]))
    r["pre_change_mm"] = ""
    if changed.any():
        idx = int(np.argmax(changed))
        ref = p.parent.parent/"0"/p.name
        with np.load(ref) as base:
            xyz0 = base["links"][:idx,:,:3]
        if len(xyz0)==idx:
            with np.load(p) as data:
                r["pre_change_mm"] = float(np.max(np.abs(xyz0 - data["links"][:idx,:,:3]))) * 1000
    if a == 0:
        old = plan.trial_path("response",h,r["start_cm"])
        prev = score.score(old)
        with np.load(p) as x, np.load(old) as y:
            r["identical_links"] = int(np.array_equal(x["links"],y["links"]))
        r["previous_straight"] = prev["straight"]
        r["previous_status"] = prev["status"]
    else:
        r.update(identical_links="",previous_straight="",previous_status="")
    return r


def aggregate(rows):
    for h in sorted({r["cm"] for r in rows}):
        for a in SHIFTS:
            g = [r for r in rows if r["cm"]==h and r["advance_cm"]==a]
            if not g:
                continue
            tilts = [r["tilt_max_deg"] for r in g]
            yield dict(cm=h,advance_cm=a,n=len(g),straight=sum(r["straight"] for r in g),
                       tips=sum(r["status"]=="tip" for r in g),
                       blocked=sum(r["status"]=="blocked" for r in g),
                       triggered=sum(r["start_change_s"]!="" for r in g),
                       front=sum(r["front_s"]!="" for r in g),
                       both_rear_before35=sum(r["rear_before35"]==2 for r in g),
                       rear_peak_fx_median_N=np.median([r["rear_peak_fx_N"] for r in g]),
                       tilt_mean=np.mean(tilts),tilt_min=min(tilts),tilt_max=max(tilts))


def verify(run):
    metas = [json.loads(p.read_text()) for p in (ROOT/run).glob("*_scene.json")]
    assert metas and all(meta==metas[0] for meta in metas)
    for name in ("simulate.py","landing.py"):
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==metas[0]["hashes"][name]


def main():
    verify("main")
    rows = [inspect(path(a,h,d)) for h in HEIGHTS for a in SHIFTS for d in plan.DISTS]
    score.write(ROOT/"trials.csv",rows)
    score.write(ROOT/"summary.csv",list(aggregate(rows)))
    if (ROOT/"repeat").exists():
        verify("repeat")
        assert {p for p in (ROOT/"repeat").glob("*/*.npz")} == {
            path(a,h,d,"repeat") for a in (0,4,5) for h in (10,11) for d in plan.DISTS}
        rep = []
        for p in sorted((ROOT/"repeat").glob("*/*.npz")):
            rr = inspect(p)
            orig = next(r for r in rows if (r["advance_cm"],r["id"])==(rr["advance_cm"],rr["id"]))
            rr.update(main_status=orig["status"],main_straight=orig["straight"],main_tilt=orig["tilt_max_deg"])
            rep.append(rr)
        score.write(ROOT/"repeat.csv",rep)


if __name__ == "__main__":
    main()
