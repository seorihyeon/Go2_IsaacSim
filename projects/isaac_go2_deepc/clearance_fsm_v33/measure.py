"""Check lag on the v32 calibration subset and measure comparable first interventions."""
import numpy as np
from audit import ROOT, path, plan, score, previous_path, forecast_trace, approach


def calibrate():
    errors = {tau: [] for tau in range(5,61,5)}
    for h in (10,11,12):
        for d in plan.DISTS:
            p = previous_path(path(0,h,d))
            b,f,stop,_ = score.load(p)
            with np.load(p) as z:
                vel,force = z["vel"],z["step_force"]
                for k,i,cur,pred,cosine,u,trim in z["events"]:
                    k,i = int(k),int(i)
                    if pred<=0 or np.dot(b[k-1,3:5],b[k-1,3:5])>.09:
                        continue
                    # First 90 ms, before a horizontal edge force of at least 5 N.
                    limit = min(18,stop-k)
                    hit = np.flatnonzero(abs(force[k:k+limit+1,i,0])>=5)
                    if len(hit):
                        limit = int(hit[0])-1
                    if limit < 1:
                        continue
                    for tau in errors:
                        trace = forecast_trace(b[k-1],f[k-1,i],float(vel[k,0]),trim,h,i-2,0.,0.,tau)
                        errors[tau].extend(trace[1:limit+1]-f[k:k+limit,i][:,[0,2]])
    rows = []
    for tau,values in errors.items():
        x,z = 1000*np.sqrt(np.mean(np.square(values),axis=0))
        rows.append(dict(tau_ms=tau,n=len(values),x_rmse_mm=x,z_rmse_mm=z))
    return rows


def first_pair(p):
    old = previous_path(p)
    with np.load(p) as a, np.load(old) as b:
        selected = np.flatnonzero(a["forecasts"][:,2])
        if not len(selected):
            return
        n = selected[0]
        event = a["events"][n]
        k,leg = map(int,event[:2])
        t,z,_ = a["forecasts"][n]
        ref = b["events"]
        same = ref[(ref[:,0]==k)&(ref[:,1]==leg)]
        start = np.flatnonzero(abs(a["timing_m"][:,leg-2])>1e-9)
        if (not len(start) or start[0]!=k+9 or k+30>min(int(a["stop"]),int(b["stop"]))
            or len(same)!=1 or not np.allclose(event,same[0],rtol=0,atol=1e-9)):
            return
        if not np.array_equal(a["links"][:k+9],b["links"][:k+9]):
            return
        base = a["links"][k-1,0]
        if 2*np.degrees(np.arcsin(min(1.,np.linalg.norm(base[3:5]))))>=35:
            return
        # Project the timing change alone through the actual pre-command rotation.
        # This is a component of the reference, not measured displacement.
        dx = a["timing_m"][k:k+30,leg-2]
        peak = int(np.argmin(dx))
        x,y,rot_z,w = a["links"][k+peak-1,0,3:7].astype(float)
        result = dict(cm=int(p.name[3:5]),advance_cm=int(p.parent.name),start_cm=int(p.stem.split("_")[3]),
                      leg="RL" if leg==2 else "RR",lift_s=(k-400)*.005,
                      peak_adjustment_ms=peak*5,body_x_delta_cm=dx[peak]*100,
                      projected_z_delta_cm=2*(x*rot_z-y*w)*dx[peak]*100,
                      predicted_ms=t*1000,predicted_bottom_cm=z*100)
        for title,file,data in [("original",old,b),("delay",p,a)]:
            foot = score.load(file)[1]
            sec,height = approach(foot[k-1:k+30,leg][:,[0,2]])
            result[title+"_ms"] = sec*1000 if sec>=0 else ""
            result[title+"_bottom_cm"] = height*100 if sec>=0 else ""
            result[title+"_peak_N"] = float(abs(data["step_force"][k:k+31,leg,0]).max())
            result[title+"_x_cm"] = foot[k+29,leg,0]*100
            result[title+"_straight"] = score.score(file)["straight"]
        # Decompose the height difference using the same clock, then the later crossing.
        result.update(same_clock_cm="",later_cm="",descending_before="",descending_after="")
        if result["original_ms"]!="" and result["delay_ms"]!="":
            old_time = result["original_ms"]
            new_time = result["delay_ms"]
            z_delay = (foot[k-1:k+30,leg,2]-.022)*100
            z_old = (score.load(old)[1][k-1:k+30,leg,2]-.022)*100
            ms = np.arange(31)*5
            at_old = float(np.interp(old_time,ms,z_delay))
            result.update(same_clock_cm=at_old-result["original_bottom_cm"],
                          later_cm=result["delay_bottom_cm"]-at_old,
                          descending_before=int(result["original_bottom_cm"]<np.interp(old_time-10,ms,z_old)),
                          descending_after=int(result["delay_bottom_cm"]<np.interp(new_time-10,ms,z_delay)))
        return result


def pairs():
    return [row for p in sorted((ROOT/"main").glob("*/*.npz")) if (row:=first_pair(p))]


if __name__=="__main__":
    score.write(ROOT/"lag.csv",calibrate())
    score.write(ROOT/"pairs.csv",pairs())
