from pathlib import Path
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
try:
    from pxr import Usd,UsdGeom
    stage=Usd.Stage.Open(str(Path(__file__).resolve().parent.parent/'navigation_photo_v3/results/dev1_baseline/scene_snapshot.usda'))
    for path in ['/World/Go2/base/collisions/mesh_0','/World/Go2/FL_thigh/collisions/mesh_0','/World/Go2/FL_foot/collisions/mesh_0']:
        p=stage.GetPrimAtPath(path)
        print('SCHEMA_INSPECT',path,p.GetTypeName(),{a.GetName():a.Get() for a in p.GetAttributes() if a.GetName() in ['size','radius','height','axis','extent','xformOp:scale','xformOp:orient','xformOp:translate']},flush=True)
except BaseException:
    import traceback
    print(traceback.format_exc(),flush=True)
finally:app.close()
