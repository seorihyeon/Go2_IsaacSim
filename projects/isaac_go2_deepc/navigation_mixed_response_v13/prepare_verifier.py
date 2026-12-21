from pathlib import Path
R=Path(__file__).resolve().parent;s=(R/'verify_v11.py').read_text()
def sub(old,new,count=1):
    global s
    assert s.count(old)==count,(old,s.count(old));s=s.replace(old,new)
sub('def guard_trajectory(u,h,pose,v,method):','def guard_trajectory(u,h,pose,v,method,model=None):')
sub('load() if method==2 else None','model if method==2 else None')
sub('def proposed_subset(a,previous,indices):','def proposed_subset(a,previous,indices,sampler_policy=0):')
sub('            if i<450:', '''            if sampler_policy and i<1000:
                targets=[[-.15,0,0],[-.145,0,0],[-.14,0,0],[-.13,0,0],[0,-.2,0],[0,.2,0],[-.15,-.2,0],[-.15,.2,0],[-.15,-.16,0],[-.15,.16,0],[.15,0,0],[.3,0,0],[.15,-.2,0],[.15,.2,0],[.3,-.2,0],[.3,.2,0],[0,0,-.7],[0,0,.7],[0,0,0],[.075,0,0]]
                out[j]=targets[i%20] if j<=[6,12,18,24,29][(i//20)%5] else [0,0,0]
            elif not sampler_policy and i<450:''')
sub("contract=C_MODES_BY_ID[expected_raw];assert method==contract['body_id']", "contract=C_MODES_BY_ID[expected_raw];assert method==contract['body_id'];close(a['model_contract'].ravel(),[contract[k] for k in ['model_policy','sampler_policy','selection_policy']])")
old="    constrained=constrain(weighted,m);close(constrained,seq(a,'constrained'));filtered=sg(constrained,a['history_before']);close(filtered,seq(a,'post_sg'))\n    projected=project(filtered,obs['applied'],1);close(projected,seq(a,'projected'))"
new="""    constrained=constrain(weighted,m);close(constrained,seq(a,'constrained'))
    selected=int(a['candidate_selection'].ravel()[0]);assert int(a['candidate_selection'].ravel()[2])==contract['selection_policy']
    if contract['selection_policy']:
        g=a['map_geometry'].ravel().astype(float);geometry=[g[0]+g[1],g[2]+g[3],g[4]+g[5]];bounds=footprint_bounds()
        feasible_mask=input_mask(bank,obs['applied'],1);expected_index=-1
        if status!=5 and free_pose(*obs['pose'],a['costmap'],geometry,bounds):
            for i in np.argsort(cost,kind='stable'):
                if not feasible_mask[i] or not np.isfinite(cost[i]):continue
                path_i=guard_trajectory(bank[i],h,obs['pose'],velocity,method,model)
                if all(free_pose(*p,a['costmap'],geometry,bounds) for p in path_i):expected_index=int(i);break
        assert selected==expected_index,(selected,expected_index)
        filtered=bank[selected] if selected>=0 else np.zeros_like(constrained)
    else:
        assert selected==-1;filtered=sg(constrained,a['history_before'])
    close(filtered,seq(a,'post_sg'))
    projected=project(filtered,obs['applied'],1);close(projected,seq(a,'projected'))
    if contract['selection_policy'] and selected>=0:close(projected,bank[selected],2e-6)"""
sub(old,new)
sub('indices=[0,5,22,44,449,450,1999]', "indices=list(range(100))+[999,1000,1999] if contract['sampler_policy'] else [0,5,22,44,449,450,1999]\n    if selected>=0:indices=sorted(set(indices+[selected]))")
sub("proposed_subset(a,obs['applied'],indices)","proposed_subset(a,obs['applied'],indices,contract['sampler_policy'])")
sub("    path3=guard_trajectory(projected,h,obs['pose'],velocity,method);", "    path3=guard_trajectory(projected,h,obs['pose'],velocity,method,model);")
sub("shadow=guard_trajectory(projected,h,obs['pose'],velocity,1 if method==2 else 2)","shadow=guard_trajectory(projected,h,obs['pose'],velocity,1 if method==2 else 2,load(0))")
sub("    elif status==4:assert not valid,'Guard passed but controller stopped as invalid'", "    elif status==4:assert not valid,'Guard passed but controller stopped as invalid'\n    elif status==6:assert contract['selection_policy'] and selected<0\n    elif status==5:pass")
sub(";model=load();metrics=[]", ";mode=json.loads((folder/'result.json').read_text())['mode'];model=load(C_MODES[mode]['model_policy']);metrics=[]")
sub("in [0,4,5]", "in [0,4,5,6]")
sub("VERIFIED_V11", "VERIFIED_V13")
(R/'verify_v13.py').write_text(s,encoding='utf-8');print('V13_VERIFIER_READY')
