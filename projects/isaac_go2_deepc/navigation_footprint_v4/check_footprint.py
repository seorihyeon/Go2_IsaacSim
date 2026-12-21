"""Hand-calculated geometry, route and adapter boundaries."""
from pathlib import Path
import copy,json,tempfile,shutil
import numpy as np
from footprint import nav_parameters,configuration
from layout import build_layout
from verify_robot_geometry import direct_gate,reconstruct,verify
from analyze import read_rows,polygon,gap_to_rect
from runtime_geometry import ProxyMonitor

HERE=Path(__file__).resolve().parent
# Hand values, not produced by the YAML renderer or polygon helper.
expected={'legacy':([[.5,.32],[.5,-.32],[-.5,-.32],[-.5,.32]],.08),
          'measured':([[.38,.39],[.38,-.37],[-.53,-.37],[-.53,.39]],.03)}
for profile,(points,padding) in expected.items():
    text=nav_parameters(profile)
    lines=[line.strip() for line in text.splitlines()]
    got=[json.loads(line.split("'",2)[1]) for line in lines if line.startswith('footprint:')]
    assert got==[points,points]
    assert [float(line.split(':',1)[1]) for line in lines if line.startswith('footprint_padding:')]==[padding,padding]
# Asymmetric rectangle away from room boundaries: x=5, obstacle starts6 =>.62.
b=[-.53,.38,-.37,.39];obstacle=[6.,7.,-.5,.5]
assert abs(gap_to_rect(polygon(5,0,0,b),obstacle)-.62)<1e-12
monitor=ProxyMonitor([obstacle],b)
assert abs(monitor.gap(np.array([5.,0.,0.]))-.62)<1e-12
# After a 90degree rotation, max-x=.37 => gap=.63.
assert abs(gap_to_rect(polygon(5,0,np.pi/2,b),obstacle)-.63)<1e-12
assert abs(monitor.gap(np.array([5.,0.,np.pi/2]))-.63)<1e-12
metadata={'shapes':[dict(corners_link=[[1.,0.,0.]],link_index=0)]}
transforms=np.array([[[2.,3.,4.,0.,0.,2**-.5,2**-.5]]])
assert np.allclose(reconstruct(transforms,metadata),[[[2.,4.,4.]]],atol=1e-12)
def row(t,xmin,xmax,ymin=.3,ymax=.9):
    return dict(t=t,collider_world_xmin=xmin,collider_world_xmax=xmax,collider_world_ymin=ymin,collider_world_ymax=ymax)
parts=build_layout('pulled_chairs')
before=row(0,2.,2.9);middle=row(1,2.8,3.7);exit=row(2,3.66,4.55)
assert direct_gate([before,middle,exit],parts)['direct_gate_passed']
assert not direct_gate([before,middle,row(2,3.3,4.2)],parts)['direct_gate_passed'],'Root crossing is insufficient'
assert not direct_gate([before,row(1,2.8,3.7,-3.,-2.5),exit],parts)['direct_gate_passed'],'Outer excursion cannot become direct pass'
# Live physical transforms corruption must be rejected independently of pose trace.
source=HERE/'results/dev1_measured_pulled_chairs'
if source.is_dir():
    physics=read_rows(source/'physics_trace.csv');scene=json.loads((source/'scene_geometry.json').read_text())
    with tempfile.TemporaryDirectory(dir=HERE/'work',prefix='geometry_negative_') as temp:
        temp=Path(temp);shutil.copy2(source/'collision_geometry.json',temp/'collision_geometry.json')
        with np.load(source/'link_transforms.npz') as data:poses=data['transforms'].copy()
        # Moving a non-extremal hip by2cm can leave all tested outer bounds
        # unchanged. Shift all non-root links2m so the physical exterior must change.
        poses[0,1:,0]+=2.
        np.savez_compressed(temp/'link_transforms.npz',transforms=poses)
        rejected=False
        try:verify(temp,physics,scene)
        except AssertionError:rejected=True
        assert rejected,'Changed leg pose cannot retain successful geometry verification'
(HERE/'results/footprint_boundary_checks.json').write_text(json.dumps(dict(
    both_costmaps_per_profile=True,asymmetric_rotation_hand_values=True,
    quaternion_90deg_hand_value=True,root_crossing_rejected=True,outer_excursion_rejected=True,
    corrupted_live_link_pose_rejected=source.is_dir()),indent=2)+'\n',encoding='utf-8')
print('SHAPE_PADDING_ROTATION_WHOLE_BODY_GATE_AND_LIVE_TRANSFORM_NEGATIVES_PASS')
