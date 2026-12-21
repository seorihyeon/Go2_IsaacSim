"""Secondary comparison of GoalCritic on realized closed-loop commands, with no simulated look-ahead data in the predictor."""
from events import R,dest,np,model,rollout,csv,json,write_csv
from mode_paths import branches
def evaluate():
    table=[]
    m=model('imm')
    for t in json.loads((R/'protocol.json').read_text())['trials']:
        folder=dest/t['name']
        if not (folder/'selection_audit.json').is_file():continue
        record=json.loads((folder/'result.json').read_text())
        goal=np.array(record['goal_xy'])
        trace=list(csv.DictReader((folder/'trace.csv').open()))
        def vals(columns):return np.array([[float(r[k]) for k in columns.split()] for r in trace])
        pose=vals('x y yaw');u=vals('applied_vx applied_vy applied_wz')
        state=vals('vx vy wz roll pitch height')
        k0=next(i for i,r in enumerate(trace) if float(r['t'])>=record['goal_time']-1e-6)
        for k in range(k0,len(trace)-30,30):
            cmd=u[k+1:k+31];actual=pose[k+1:k+31]
            if any(r['sync_kind']!='fresh' or float(r['sync_status'])!=0 or float(r['goal_distance'])<=.25 for r in trace[k:k+30]):continue
            if (np.linalg.norm(cmd[:,:2],axis=1)>=.03).sum()<24:continue
            h=np.c_[state[k-5:k+1],u[k-5:k+1]]
            average,_=rollout(h,cmd,pose[k],2,m)
            paths,pr=branches(h,cmd[None],pose[k],m)
            w=pr[0].mean(0)
            branch_xy=paths[0,:,:,3:5]
            def cost(x):return np.linalg.norm(x-goal,axis=-1).mean(0)*5
            truth=cost(actual[:,:2]);base=cost(average[:,:2]);c=cost(branch_xy)
            branched=w@c
            current=np.linalg.norm(pose[k,:2]-goal)*5
            speed=np.linalg.norm(state[k+1:k+31,:2],axis=1).mean()
            ex=np.linalg.norm(actual[:,:2]-pose[k,:2],axis=-1).max()
            table.append(dict(controller=t['arm'],mission=t['mission'],seed=t['seed'],start_s=(k-k0)/10,stall=speed<.01 and ex<.02,
                excursion_m=ex,measured_speed_m_s=speed,static_cost=current,actual_cost=truth,mean_path_cost=base,mode_cost=branched,
                actual_gain_cm=(current-truth)*20,imm_gain_cm=(current-base)*20,branch_gain_cm=(current-branched)*20,
                w_stall=w[0],w_transition=w[1],w_move=w[2],cost_stall=c[0],cost_transition=c[1],cost_move=c[2]))
    write_csv('goal_replay.csv',table)
    for a in ['all','stall']:
        q=[r for r in table if a=='all' or r['stall']]
        if q:
            print(a,len(q),[(k,round(float(np.median([r[k] for r in q])),4)) for k in ('actual_gain_cm','imm_gain_cm','branch_gain_cm','w_stall')])
            print('over 2 cm',sum(r['imm_gain_cm']>2 for r in q),sum(r['branch_gain_cm']>2 for r in q))
if __name__=='__main__':evaluate()
