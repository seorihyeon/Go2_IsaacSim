import math
def blocks(rows,goal_time):
    start=next((i for i,r in enumerate(rows) if r['t']>goal_time+1e-8),len(rows));result=[];longest=streak=0
    for i in range(max(1,start),len(rows)-9,10):
        block=rows[i:i+10];before=rows[i-1];assert abs(block[-1]['t']-before['t']-1)<1e-7
        source_acks=rows[i-1:i+9]
        active=all(r['sync_kind']=='fresh' and r['sync_status']==0 for r in source_acks) and all(r['goal_distance']>.25 for r in block)
        fraction=sum(math.hypot(r['applied_vx'],r['applied_vy'])>=.03 for r in block)/10
        gain=before['goal_distance']-block[-1]['goal_distance'];speed=math.fsum(math.hypot(r['vx'],r['vy']) for r in block)/10
        progress_stall=active and fraction>=.8 and gain<.02;translation_stall=progress_stall and speed<.01
        streak=streak+1 if translation_stall else 0;longest=max(longest,streak)
        result.append(dict(start_s=before['t']-goal_time,end_s=block[-1]['t']-goal_time,active=active,command_active_fraction=fraction,goal_distance_gain_m=gain,mean_body_speed_m_s=speed,progress_stall=progress_stall,translation_stall=translation_stall))
    return result,longest
