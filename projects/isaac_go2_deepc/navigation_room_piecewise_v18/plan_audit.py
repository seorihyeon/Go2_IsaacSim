"""Recover the Navfn route through the chair cross-section from received /plan paths."""
from room_results import D,plan,load,save,json,sys

def cross(path):
    for a,b in zip(path,path[1:]):
        if a[0] <= 3.3 <= b[0] and b[0]>a[0]:
            return a[1]+(b[1]-a[1])*(3.3-a[0])/(b[0]-a[0])

def inspect(t):
    n=t['name']
    paths=load(D/(n+'_paths.json'))
    t0=load(D/n/'result.json')['goal_time']
    history=[];track=[]
    for q in paths:
        p=q['points'];sec=round(q['t']-t0,2)
        if not p or sec<0:continue
        if track and track[-1][0]==sec:track.pop()
        track.append([sec,[[round(x,3),round(y,3)] for x,y in p[::3]+[p[-1]]]])
        if p[0][0]>=3.3:continue
        y=cross(p)
        if y is None:continue
        tag='outer' if y<-2.2 else 'center' if 0<y<1.25 else 'other'
        if not history or history[-1][1]!=tag:history.append((sec,tag,round(y,3)))
    assert history and track
    a=history[0];b=next((e for e in history if e[1]=='outer'),None)
    return dict(name=n,publications=len(paths),first_sec=a[0],first_route=a[1],first_y_m=a[2],
                first_outer_sec=None if b is None else b[0],changes=len(history)-1,transitions=json.dumps(history)),track
def main(partial):
    out=[];tracks={}
    for t in plan['trials']:
        if partial and not (D/(t['name']+'_paths.json')).exists():continue
        row,track=inspect(t)
        print(t['name'],row['transitions'][:200])
        out.append(row);tracks[t['name']]=track
    if not partial:
        save('plan_changes.csv',out)
        (D/'plans.json').write_text(json.dumps(tracks,separators=(',',':')))
if __name__=='__main__':main('--partial' in sys.argv)
