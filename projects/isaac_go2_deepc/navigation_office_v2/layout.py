"""Authored practice furniture dimensions, not a commercial furniture dataset."""
BOUNDS = [-.8, 12.8, -2.9, 2.9]
GOAL = [10., 0.]
HEIGHTS = [.12, .32, .46, .62]
SCENARIOS = ['wide120', 'medium100', 'tight080', 'detour070', 'blocked060', 'slalom']
GAPS = {'wide120':1.2, 'medium100':1., 'tight080':.8, 'detour070':.7, 'blocked060':.6}


def build_layout(scenario):
    components = []
    def add(name, center, size, family, color):
        components.append(dict(name=name, center=center, size=size, family=family, color=color))
    for i,(x,y,sx,sy) in enumerate([(-.9,0.,.2,8.),(12.9,0.,.2,8.),
                                  (6.,-3.45,14.,1.1),(6.,3.45,14.,1.1)]):
        add('Wall'+str(i),[x,y,1.],[sx,sy,2.],'wall',[.38,.43,.49])
    def chair(i,x,y,side):
        prefix=f'Chair{i}'
        add(prefix+'_Seat',[x,y,.46],[.5,.5,.05],'seat',[.20,.51,.72])
        for j,(dx,dy) in enumerate([(-.215,-.215),(-.215,.215),(.215,-.215),(.215,.215)]):
            add(prefix+f'_Leg{j}',[x+dx,y+dy,.2175],[.04,.04,.435],'leg',[.24,.27,.30])
        add(prefix+'_Back',[x,y+side*.23,.665],[.5,.04,.36],'back',[.20,.51,.72])
    def desk(i,x,y0,y1):
        # Large desk / meeting table; solid modesty panel under the desktop.
        y=(y0+y1)/2
        width=y1-y0
        add(f'Desk{i}_Top',[x,y,.75],[.9,width,.05],'desktop',[.64,.43,.25])
        add(f'Desk{i}_Panel',[x,y,.40],[.055,width,.55],'panel',[.48,.34,.25])
        for j,(dx,dy) in enumerate([(-.4,-width/2+.05),(-.4,width/2-.05),(.4,-width/2+.05),(.4,width/2-.05)]):
            add(f'Desk{i}_Leg{j}',[x+dx,y+dy,.3625],[.05,.05,.725],'leg',[.26,.29,.32])
    if scenario == 'probe':
        for i,y in enumerate([-.6,-.2,.2,.6]):
            add(f'ProbeLeg{i}',[2.,y,.2],[.04,.04,.4],'probe_leg',[.9,.4,.1])
    elif scenario == 'slalom':
        desk(0,3.,-.1,2.9)
        desk(1,6.,-2.9,.1)
        for i,(x,y,side) in enumerate([(2.5,-.4,1),(3.5,-.4,1),(5.5,.4,-1),
                                       (6.5,.4,-1),(8.3,-1.8,-1),(8.3,1.8,1)]):
            chair(i,x,y,side)
    else:
        gap=GAPS[scenario]
        for i,side in enumerate([-1,1]):
            chair(i,5.,side*(gap/2+.25),side)
            desk(i,8.5 if scenario=='detour070' and side==1 else 5.,
                 gap/2+.5 if side==1 else -2.9,
                 2.9 if side==1 else -gap/2-.5)
        for i,(x,y,side) in enumerate([(2.8,-2.,-1),(2.8,2.,1),(7.8,-2.,-1),(7.8,2.,1)],2):
            chair(i,x,y,side)
    return components


def safety_rectangles(components):
    # Projection of components intersecting a conservative robot-height band.
    return [[b['center'][0]-b['size'][0]/2,b['center'][0]+b['size'][0]/2,
             b['center'][1]-b['size'][1]/2,b['center'][1]+b['size'][1]/2]
            for b in components if b['center'][2]-b['size'][2]/2 < .65
            and b['center'][2]+b['size'][2]/2 > .05]
