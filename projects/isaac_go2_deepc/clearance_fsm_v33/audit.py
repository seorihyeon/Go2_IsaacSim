"""Re-score saved trials and check the observed input changes independently of landing.py."""
import sys, json, hashlib
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
V30 = ROOT.parent / "response_mpc_v30"
V32 = ROOT.parent / "edge_fsm_v32"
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


def estimate(root, vx, trim, h, j):
    # Independent calculation for a phase-50 lift, 30 ticks to touchdown.
    x,y,z,w = root[3:]
    roll = np.arctan2(2*(x*w+y*z), 1-2*(x*x+y*y))
    pitch = np.arcsin(np.clip(2*(w*y-x*z),-1,1))
    yaw = np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    stride = .124
    tx = -.1934 + stride*(.5+np.clip(trim+.008*(.5-vx),-.09,.12)) + .28*np.clip(pitch,-.18,.18)
    ty = (.1625 if j==0 else -.1625) + stride*np.clip(-1.25*(root[1]-4*h)-.5*yaw,-.12,.12) - .28*np.clip(roll,-.16,.16)
    cosine = 1-2*(y*y+z*z)
    return (root[0]+.15*vx+cosine*tx+2*(x*y-z*w)*ty-2*(x*z+y*w)*.298, cosine)


def previous_path(p):
    return V32/p.parent.parent.name/p.parent.name/p.name


def approach(points):
    # Interpolate the first forward crossing of the sphere's leading edge.
    if points[0,0]>=0:
        return -1.,0.
    i = np.flatnonzero((points[1:,0]>=-.022)&(np.diff(points[:,0])>0))
    if not len(i):
        return -1.,0.
    k = i[0]
    x,z = points[k]
    dx,dz = points[k+1]-points[k]
    f = np.clip((-.022-x)/dx,0,1)
    return .005*(k+f),z+f*dz-.022


def forecast_trace(root, foot, vx, trim, h, j, start, end, tau_ms=25):
    # Independent vectorized body-to-world projection of the original box40.
    x,y,z,w = root[3:]
    R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                  [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    roll = np.arctan2(R[1,1], R[1,2])
    pitch = np.arcsin(np.clip(-R[1,0],-1,1))
    yaw = np.arctan2(2*(w*z+x*y),R[0,0])
    ms = np.arange(5,151,5)
    s = (ms+2)/152
    def curve(t):
        t=np.clip(t,0,1)
        return (3-2*t)*t*t
    stride = .4*(.31-(ms+250)/400+curve(s))
    stroke = curve((ms-43.6)/60.8)
    shift = np.clip(trim+.008*(.5-vx),-.09,.12)
    dx = (-.1934 + stride*(.50+shift) + .2*(stroke-curve(s))
          + .28*np.clip(pitch,-.18,.18) + start + (end-start)*stroke)
    dy = ((.1625 if j==0 else -.1625) + stride*np.clip(-1.25*(root[1]-4*h)-.5*yaw,-.12,.12)
          - .28*np.clip(roll,-.16,.16))
    dz = -.298+.12*np.sin(np.pi/2*np.minimum(1,np.minimum(s,1-s)/.30))**2
    goals = np.column_stack((dx,dy,dz))@R.T + root[[0,2]]
    goals[:,0] += vx*ms/1000
    # Discrete exponential impulse response with tau=25 ms.
    decay = np.exp(-5./tau_ms*np.arange(31))
    out = np.array([np.convolve(col,decay)[:30] for col in goals.T]).T
    out = out*(1-decay[1])+foot[[0,2]]*decay[1:,None]
    return np.vstack((foot[[0,2]],out))


def inspect(p, log=None):
    a = int(p.parent.name)
    r = score.score(p)
    h = r["cm"]
    b, feet, stop, _ = score.load(p)
    with np.load(p) as z:
        assert int(z["mode"]) == a and len(b) == stop + 300
        state, extra, force, above = z["stage"], z["advance_m"], z["step_force"], z["above"]
        delta = z["applied"] - z["u"]
        timing = z["timing_m"]
        planned = np.zeros_like(timing)
        expected = np.zeros_like(delta)
        expected[:,[6,9]] = (extra + timing) * 1000
        np.testing.assert_allclose(delta, expected, atol=1e-9, rtol=0)
        assert np.all((extra >= -1e-10) & (extra <= a*.01+1e-10))
        assert np.all(extra[stop+32:] == 0)
        assert np.all(np.diff(state) >= 0)
        assert not np.any(extra[state < 4])
        changed = np.any(abs(timing)>1e-10, axis=1)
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
        events = z["events"]
        vx = z["vel"][:,0].astype(float)
        assert len(events)==len(set(events[:,0]))
        by_tick = {int(e[0]):e for e in events}
        assert len(events)==len(z["forecasts"])
        forecasts = {int(e[0]):f for e,f in zip(events,z["forecasts"])}
        selected = 0
        rejects = 0
        for j in range(2):
            np.testing.assert_array_equal(np.maximum.accumulate(confirmed(on[:,2+j])),above[:stop,j])
            # At 80 ticks/cycle, RL wraps at 40 and RR at 0. Only central swing may change x.
            ticks = (np.arange(1,stop) + (40 if j==0 else 0)) % 80
            assert np.all(np.abs(np.diff(extra[:stop,j]))[(ticks < 59)|(ticks>71)] < 1e-12)
            # Independently check every completed endpoint against contact at lift-off.
            for lift in np.flatnonzero(ticks == 50)+1:
                active = gate[:lift+1].any() and not above[lift,j]
                want = 0.
                if active:
                    e = by_tick.pop(lift)
                    pred, cosine = estimate(b[lift-1],vx[lift],e[6],h,j)
                    current = feet[lift-1,2+j,0]
                    assert e[1]==2+j
                    np.testing.assert_allclose(e[2:5],[current,pred,cosine],atol=2e-6,rtol=0)
                    if current>=.022:
                        why = "already_over"
                    elif pred>=.022:
                        why = "clears"
                    elif cosine<=0 or pred+a*.01*cosine<0:
                        why = "short"
                    elif a:
                        why = "apply"
                        want = a*.01
                        selected += 1
                    else:
                        why = "zero"
                    assert abs(e[5]-want) < 1e-10, (p,e,why)
                    dt,height,delay = forecasts[lift]
                    initial = extra[lift,j]
                    check_t,check_z = approach(forecast_trace(b[lift-1],feet[lift-1,2+j],vx[lift],e[6],h,j,initial,want))
                    np.testing.assert_allclose([dt,height],[check_t,check_z],atol=1e-5,rtol=0,err_msg=f"{p} {lift}")
                    assert bool(delay)==(dt>=0 and height<h*.01+.01)
                    if delay:
                        idx = np.arange(lift,min(lift+22,stop))
                        ms = (idx-lift)*5
                        def smoothstep(t):
                            t = np.clip(t,0,1)
                            return t**2*(3-2*t)
                        planned[idx,j] = (.2+want-initial)*(smoothstep((ms-53.6)/50.8)-smoothstep((ms-43.6)/60.8))
                    if not want:
                        rejects += 1
                    if log is not None:
                        observed = feet[lift+29,2+j,0] if lift+30<=stop else None
                        fx = np.abs(force[lift:min(lift+31,stop),2+j,0])
                        peak = lift+int(np.argmax(fx))
                        real_t,real_z = approach(feet[lift-1:min(lift+30,stop),2+j][:,[0,2]])
                        log.append(dict(delay_ms=int(delay)*10,edge_ms=dt*1000 if dt>=0 else "",
                              predicted_bottom_cm=height*100 if dt>=0 else "",
                              measured_edge_ms=real_t*1000 if real_t>=0 else "",
                              measured_bottom_cm=real_z*100 if real_t>=0 else "",id=p.stem,cm=h,start_cm=r["start_cm"],advance_cm=a,
                              leg="RL" if j==0 else "RR",lift_s=(lift-400)*.005,
                              now_cm=100*current,pred_cm=100*e[3],adjusted_cm=100*e[3]+a*cosine,
                              reason=why,endpoint_cm=100*want,
                              peak_abs_fx_N=float(fx.max()),
                              bottom_at_peak_cm=(feet[peak-1,2+j,2]-.022)*100 if fx.max()>=5 else "",
                              actual_cm="" if observed is None else 100*observed,
                              tilt_deg=float(np.degrees(2*np.arcsin(min(1,np.linalg.norm(b[lift-1,3:5]))))),
                              error_cm="" if observed is None or a else 100*(observed-e[3])))
                if lift+21 < stop:
                    assert abs(extra[lift+21,j]-want) < 1e-10, (p,j,lift)
                    if active and lift+30 < stop and (first_touch is None or lift+30 < first_touch[0]):
                        first_touch = (lift+30,j+2)
        assert not by_tick
        np.testing.assert_allclose(timing[:stop],planned[:stop],atol=1e-10,rtol=0)
        assert not np.any(timing[stop+32:])
        r.update(delayed=int(z["forecasts"][:,2].sum()),max_timing_mm=abs(timing).max()*1000)
        r.update(eligible=len(events),selected=selected,skipped=rejects)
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
                 peak_endpoint_mm=1000*extra.max(),stage_end=int(state[-1]),
                 rear_before35=int(rear.sum()),left_before35=int(rear[0]),right_before35=int(rear[1]),
                 rear_peak_fx_N=fx.max(),rear_abs_fx_Ns=fx.sum()*.005,
                 both_margin_cm=(feet[399:end-1,2:,0].min(axis=1).max()-.022)*100,
                 reason=str(z["reason"]))
    old = previous_path(p)
    prev = score.score(old)
    with np.load(old) as other, np.load(p) as curr:
        bias = other["advance_m"]
        n = min(int(other["stop"]),stop)
        diff = np.flatnonzero(np.any(abs(extra[:n]+timing[:n]-bias[:n])>1e-9,axis=1))
        k = int(diff[0]) if len(diff) else n
        links = curr["links"][:k,:,:3]
        r["pre_diff_mm"] = float(abs(links-other["links"][:k,:,:3]).max())*1000
        r["first_diff_s"] = (k-400)*.005 if len(diff) else ""
    r.update(previous_straight=prev["straight"],previous_status=prev["status"])
    return r


def aggregate(rows):
    for h in sorted({r["cm"] for r in rows}):
        for a in SHIFTS:
            g = [r for r in rows if r["cm"]==h and r["advance_cm"]==a]
            if not g:
                continue
            tilts = [r["tilt_max_deg"] for r in g]
            yield dict(cm=h,advance_cm=a,n=len(g),straight=sum(r["straight"] for r in g),
                       previous=sum(r["previous_straight"] for r in g),
                       delayed=sum(r["delayed"] for r in g),
                       previous_tips=sum(r["previous_status"]=="tip" for r in g),
                       selected=sum(r["selected"] for r in g),
                       skipped=sum(r["skipped"] for r in g),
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
    log = []
    rows = [inspect(path(a,h,d),log) for h in HEIGHTS for a in SHIFTS for d in plan.DISTS]
    score.write(ROOT/"swings.csv",sorted(log,key=lambda e:(e["cm"],e["advance_cm"],e["start_cm"],e["lift_s"])))
    score.write(ROOT/"trials.csv",rows)
    score.write(ROOT/"summary.csv",list(aggregate(rows)))
    if (ROOT/"repeat").exists():
        verify("repeat")
        assert {p for p in (ROOT/"repeat").glob("*/*.npz")} == {
            path(a,h,d,"repeat") for a in (0,4,5,6) for h in (10,11) for d in plan.DISTS}
        rep, repeated = [], []
        for p in sorted((ROOT/"repeat").glob("*/*.npz")):
            rr = inspect(p,repeated)
            orig = next(r for r in rows if (r["advance_cm"],r["id"])==(rr["advance_cm"],rr["id"]))
            rr.update(main_status=orig["status"],main_straight=orig["straight"],main_tilt=orig["tilt_max_deg"])
            rep.append(rr)
        score.write(ROOT/"repeat.csv",rep)
        score.write(ROOT/"repeat_swings.csv",sorted(repeated,key=lambda e:(e["cm"],e["advance_cm"],e["start_cm"],e["lift_s"])))


if __name__ == "__main__":
    main()
