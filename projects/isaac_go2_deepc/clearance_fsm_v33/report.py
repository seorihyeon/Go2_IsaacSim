"""Portable side-view replay. Never interpolate physics for scoring."""
from audit import previous_path, ROOT, path, score, plan, HEIGHTS, SHIFTS
import json, csv, base64
import numpy as np


def pack(p):
    root, ball, stop, head = score.load(p)
    with np.load(p) as z:
        idx = np.arange(399,len(root)-1,8)
        pose = z["links"][idx]
        body = np.concatenate([pose[:,[1,2,4,5,6,7,9,10,11,12,13,14],:3],
                               ball[idx],head[idx,None],root[idx,None,:3]],axis=1)
        pos = body[:,:,[0,2]].reshape(len(idx),36)*1000
        cmd = z["advance_m"][idx+1]*1000
        fz = z["normal"][idx+1,:,2]
        fx = abs(z["step_force"][idx+1,2:,0])
        tilt = np.degrees(2*np.arcsin(np.minimum(1,np.linalg.norm(root[idx,3:5],axis=1))))
        frame = np.column_stack((pos,cmd,fz,fx,tilt*10,z["stage"][idx+1]))
        assert frame.shape[1]==46 and abs(frame).max()<32767
        return base64.b64encode(np.rint(frame).astype("<i2").tobytes()).decode("ascii")


def read(name):
    with (ROOT/name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def series(run):
    rows = read("trials.csv" if run=="main" else "repeat.csv")
    cases = {}
    for r in rows:
        a,h,d = map(int,(r["advance_cm"],r["cm"],r["start_cm"]))
        cases[f"{h}-{a}-{d}"] = dict(ok=int(r["straight"]),status=r["status"],
              tilt=round(float(r["tilt_max_deg"]),1),front=r["front_s"],change=r["start_change_s"],
              frames=pack(path(a,h,d,run)),events=[])
        if run=="repeat":
            continue
        old = previous_path(path(a,h,d))
        prev = score.score(old)
        cases[f"{h}-{a}-{d}"]["fixed"] = dict(ok=prev["straight"],status=prev["status"],
            tilt=round(float(prev["tilt_max_deg"]),1),frames=pack(old))
    cache = {}
    for e in read("swings.csv" if run=="main" else "repeat_swings.csv"):
        key = "-".join([e["cm"],e["advance_cm"],e["start_cm"]])
        h,a,d = map(int,key.split("-"))
        k = round(float(e["lift_s"])*200)+400
        j = 2 if e["leg"]=="RL" else 3
        graphs = []
        p = path(a,h,d,run)
        for trace in (previous_path(p) if run=="main" else path(a,h,d),p):
            if trace not in cache:
                cache[trace] = score.load(trace)[1]
            foot = cache[trace][k-1:k+30,j][:,[0,2]].copy()
            foot[:,1] -= .022
            graphs.append(np.round(foot*100,3).tolist())
        cases[key]["events"].append(dict(graphs=graphs,delay=int(e["delay_ms"]),
              edge=None if not e["edge_ms"] else float(e["edge_ms"]),
              z=None if not e["predicted_bottom_cm"] else float(e["predicted_bottom_cm"]),
              measured=None if not e["measured_bottom_cm"] else float(e["measured_bottom_cm"]),
              leg=e["leg"],t=float(e["lift_s"]),p=float(e["pred_cm"]),
              u=float(e["endpoint_cm"]),reason=e["reason"],
              actual=None if e["actual_cm"]=="" else float(e["actual_cm"])))
    return cases


def build():
    cases = series("main")
    for key,repeated in series("repeat").items():
        cases[key]["repeat"] = repeated
    assert len(cases)==len(SHIFTS)*len(HEIGHTS)*len(plan.DISTS)
    data = dict(cases=cases,heights=list(HEIGHTS),shifts=list(SHIFTS),dist=list(plan.DISTS))
    source = (ROOT/"template.html").read_text(encoding="utf-8")
    (ROOT/"report.html").write_text(source.replace("@DATA@",json.dumps(data,separators=(",",":"))),
                                     encoding="utf-8")


if __name__=="__main__":
    build()
