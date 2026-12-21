"""Portable side-view replay. Never interpolate physics for scoring."""
from audit import ROOT, path, score, plan, HEIGHTS, SHIFTS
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


def build():
    rows = read("trials.csv")
    cases = {}
    for r in rows:
        a,h,d = map(int,(r["advance_cm"],r["cm"],r["start_cm"]))
        cases[f"{h}-{a}-{d}"] = dict(ok=int(r["straight"]),status=r["status"],
              tilt=round(float(r["tilt_max_deg"]),1),front=r["front_s"],change=r["start_change_s"],
              frames=pack(path(a,h,d)))
    assert len(cases)==len(SHIFTS)*len(HEIGHTS)*len(plan.DISTS)
    data = dict(cases=cases,heights=list(HEIGHTS),shifts=list(SHIFTS),dist=list(plan.DISTS))
    source = (ROOT/"template.html").read_text(encoding="utf-8")
    (ROOT/"report.html").write_text(source.replace("@DATA@",json.dumps(data,separators=(",",":"))),
                                     encoding="utf-8")


if __name__=="__main__":
    build()
