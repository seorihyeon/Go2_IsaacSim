"""Ideal self-filtered physical rays. No furniture geometry enters scan generation."""
import math
from layout import HEIGHTS


class Scanner:
    def __init__(self, query):
        self.query=query
        self.paths={'':0}
        self.path_list=['']

    def capture(self, pose, phase=0., heights=HEIGHTS):
        layers=[];hit_ids=[];ignored=0
        for height in heights:
            ranges=[];ids=[]
            for i in range(721):
                angle=-math.pi+i*math.pi/360+phase+pose[2]
                nearest=12.;path=''
                def callback(hit):
                    nonlocal nearest,path,ignored
                    collision=str(hit.collision)
                    body=str(hit.rigid_body)
                    if collision.startswith('/World/Go2/') or body.startswith('/World/Go2/'):
                        ignored+=1
                    elif hit.distance<nearest:
                        nearest=float(hit.distance);path=collision
                    return True
                self.query.raycast_all((float(pose[0]),float(pose[1]),height),
                                       (math.cos(angle),math.sin(angle),0.),12.,callback)
                if path not in self.paths:
                    self.paths[path]=len(self.path_list);self.path_list.append(path)
                ranges.append(nearest);ids.append(self.paths[path])
            layers.append(ranges);hit_ids.append(ids)
        return {'heights':list(heights),'layers':layers,'hit_ids':hit_ids,
                'fused':[min(v) for v in zip(*layers)],'self_hits_filtered':ignored,
                'angle_min':-math.pi+phase}


def expected_ray(origin,direction,components):
    # Slab intersection oracle for axis-aligned authored cubes; never used by the controller.
    closest=12.
    for b in components:
        lower=[c-s/2 for c,s in zip(b['center'],b['size'])]
        upper=[c+s/2 for c,s in zip(b['center'],b['size'])]
        near=0.;far=12.
        for j in range(3):
            if abs(direction[j])<1e-12:
                if not lower[j]<=origin[j]<=upper[j]:far=-1.;break
            else:
                a=(lower[j]-origin[j])/direction[j]
                z=(upper[j]-origin[j])/direction[j]
                near=max(near,min(a,z));far=min(far,max(a,z))
        if far>=near:closest=min(closest,near)
    return closest


def audit(scanner, pose, components):
    cases=[]
    for phase in [0.,math.pi/720]:
        observation=scanner.capture(pose,phase)
        old=scanner.capture(pose,phase,heights=[.6])
        error=0.
        for h,ranges in zip(observation['heights'],observation['layers']):
            for i,actual in enumerate(ranges):
                a=observation['angle_min']+i*math.pi/360+pose[2]
                expected=expected_ray([pose[0],pose[1],h],[math.cos(a),math.sin(a),0.],components)
                error=max(error,abs(actual-expected))
        assert error<.002, f'Native ray vs independent box intersection error: {error}'
        from collections import Counter
        counts=Counter(scanner.path_list[j] for layer in observation['hit_ids'] for j in layer if j)
        old_counts=Counter(scanner.path_list[j] for layer in old['hit_ids'] for j in layer if j)
        cases.append({'phase_deg':phase*180/math.pi,'max_native_ray_error_m':error,
                      'multi_hits':dict(counts),'single_060_hits':dict(old_counts),
                      'self_hits_filtered':observation['self_hits_filtered']})
    return {'cases':cases,'beam_spacing_at_5m_m':5*math.pi/360,
            'scope':'intersection agreement does not prove all small or occluded objects are observable'}
