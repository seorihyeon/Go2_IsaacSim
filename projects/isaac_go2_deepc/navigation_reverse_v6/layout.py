"""Photo-inspired estimated practice room. No photogrammetry or measured scale."""
BOUNDS = [-1., 12.8, -3.7, 3.7]
START = [0., 2.2]
GOAL = [11.65, -2.75]
HEIGHT_BAND = [.05, .85]  # Operational clearance: exclude travel underneath tables.
HEIGHTS = [.12, .16, .32, .46, .62, .75]
SCENARIOS = ['baseline', 'pulled_chairs', 'blocked_main']
MAP_ORIGIN = [-1.2, -3.9]
MAP_RESOLUTION = .05
MAP_SIZE = [284, 156]
CAMERA_EYE = [-5., -9., 18.]
CAMERA_TARGET = [5.8, 0., 0.]


def map_cell_occupied(x, y):
    wx=MAP_ORIGIN[0]+(x+.5)*MAP_RESOLUTION
    wy=MAP_ORIGIN[1]+(y+.5)*MAP_RESOLUTION
    return not (BOUNDS[0]<wx<BOUNDS[1] and BOUNDS[2]<wy<BOUNDS[3])


def build_layout(scenario):
    assert scenario in SCENARIOS
    parts=[]
    def add(name,center,size,family,color,opacity=1.,collide=True):
        parts.append(dict(name=name,center=center,size=size,family=family,color=color,
                          opacity=opacity,collide=collide))
    # Physical boundary remains solid to ray queries; visual transparency is not a lidar model.
    add('FrontWallA',[-1.1,-1.325,1.1],[.2,5.15,2.2],'wall',[.65,.67,.66])
    add('FrontWallB',[-1.1,3.475,1.1],[.2,.85,2.2],'wall',[.65,.67,.66])
    add('RightWall',[5.9,-3.8,1.1],[14.2,.2,2.2],'wall',[.64,.66,.65])
    add('LeftGlass',[5.9,3.8,1.1],[14.2,.2,2.2],'wall',[.72,.82,.80],.25)
    add('BackGlass',[12.9,0.,1.1],[.2,7.8,2.2],'wall',[.72,.82,.80],.25)
    for i,x in enumerate([-.9,1.5,3.9,6.3,8.7,11.1,12.7]):
        add(f'LeftWindowFrame{i}',[x,3.68,1.15],[.06,.05,2.3],'frame',[.7,.72,.72])
    for i,y in enumerate([-3.65,-1.8,.05,1.9,3.65]):
        add(f'BackWindowFrame{i}',[12.78,y,1.15],[.05,.06,2.3],'frame',[.7,.72,.72])
    add('RightPillar',[8.,-3.55,1.1],[.35,.3,2.2],'pillar',[.57,.59,.57])

    def chair(name,x,y,side):
        add(name+'_Seat',[x,y,.46],[.5,.5,.05],'seat',[.20,.25,.23])
        for j,(dx,dy) in enumerate([(-.215,-.215),(-.215,.215),(.215,-.215),(.215,.215)]):
            add(name+f'_Leg{j}',[x+dx,y+dy,.2175],[.04,.04,.435],'leg',[.30,.32,.31])
        add(name+'_Back',[x,y+side*.23,.665],[.5,.04,.36],'back',[.20,.25,.23])

    def table(name,x,y,length,width):
        add(name+'_Top',[x,y,.75],[length,width,.05],'desktop',[.70,.70,.67])
        for j,(dx,dy) in enumerate([(-length/2+.08,-width/2+.06),(-length/2+.08,width/2-.06),
                                   (length/2-.08,-width/2+.06),(length/2-.08,width/2-.06)]):
            add(name+f'_Leg{j}',[x+dx,y+dy,.3625],[.05,.05,.725],'leg',[.30,.32,.31])
        for side in [-1,1]:
            add(name+f'_Rail{side+1}',[x,y+side*(width/2-.06),.16],
                [length-.16,.04,.04],'rail',[.30,.32,.31])

    table('FrontLeft',2.8,2.2,1.4,.8)
    table('Communal',4.6,-1.25,3.2,1.4)
    table('RearMiddle',9.,1.7,1.4,.8)
    table('RearRight',10.3,-1.1,1.4,.8)
    table('FarBack',11.6,1.8,1.2,.7)
    for i,(x,y,side) in enumerate([(2.3,1.47,-1),(3.3,1.47,-1),(2.3,2.93,1),(3.3,2.93,1)]):
        if scenario=='pulled_chairs' and i==1:y-=.15
        chair('FrontChair'+str(i),x,y,side)
    for side in [-1,1]:
        for i,x in enumerate([3.4,4.2,5.,5.8]):
            y=-1.25+side*1.03
            if scenario=='pulled_chairs' and side==1 and i==0:y+=.15
            chair(f'CommunalChair{side+1}_{i}',x,y,side)
    for group,x,y in [('MidChair',9.,1.7),('RightChair',10.3,-1.1)]:
        for side in [-1,1]:
            for j,dx in enumerate([-.5,.5]):chair(f'{group}{side+1}_{j}',x+dx,y+side*.73,side)
    for i,(x,y,side) in enumerate([(11.2,1.12,-1),(12.,1.12,-1),(11.6,2.48,1)]):
        chair('BackChair'+str(i),x,y,side)
    if scenario=='blocked_main':
        add('BlockedAisleCart',[3.2,.625,.4],[.8,1.1,.8],'blocker',[.72,.24,.12])
    return parts


def safety_rectangles(components):
    low,high=HEIGHT_BAND
    return [[b['center'][0]-b['size'][0]/2,b['center'][0]+b['size'][0]/2,
             b['center'][1]-b['size'][1]/2,b['center'][1]+b['size'][1]/2]
            for b in components if b['collide'] and b['center'][2]-b['size'][2]/2<high
            and b['center'][2]+b['size'][2]/2>low]
