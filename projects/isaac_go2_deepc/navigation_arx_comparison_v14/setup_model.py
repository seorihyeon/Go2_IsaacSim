from pathlib import Path
p=Path('response_numpy.py')
src=Path('../navigation_mixed_response_v13/response_numpy.py').read_text()
s=src[:src.index('def infer')]+'''
def model(name):
    m=load(1)
    if name!='mlp':
        a=json.loads((R/'coefficients.json').read_text())[name]
        m.update(gate=a['gate'],poly=a['poly'],coef=np.asarray(a['coef']))
    return m
def region(u,gate):
    x,y,w=u.T
    return np.where(x<-.01,np.where(abs(w)>=gate[2],3,np.where(abs(y)>=gate[1],2,np.where(x<=gate[0],1,0))),4)
def features(h,u,m,poly):
    x=np.concatenate([(h[:,:,:6]-m['mean'])/m['scale'],h[:,:,6:]/m['uscale']],2).reshape(len(h),54)
    x=np.concatenate([x,u/m['uscale']],1)
    if poly:
        cmds=np.concatenate([h[:,:,6:],u[:,None]],1)/m['uscale']
        i,j=np.triu_indices(3)
        x=np.column_stack([x,(cmds[:,:,i]*cmds[:,:,j]).reshape(len(x),42)])
    return np.column_stack([x,np.ones(len(x))])
def infer(h,u,m):
    if 'coef' in m:
        z=features(h,u,m,m['poly'])
        if not m['gate']:return z@m['coef'][0]
        out=np.empty((len(h),6))
        g=region(u,m['gate'])
        for i in np.unique(g):out[g==i]=z[g==i]@m['coef'][i]
        return out
'''+src[src.index('    x=np.concatenate'):]
p.write_text(s)
