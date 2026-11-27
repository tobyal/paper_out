"""Real PhysX query regression and station visual inspection, not industrial validation."""
import argparse,json,traceback
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--station-usd',required=True);p.add_argument('--output-root',required=True)
a,_=p.parse_known_args();out=Path(a.output_root).resolve();out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':1280,'height':720,'active_gpu':0,'physics_gpu':0,'multi_gpu':False})
try:
    import omni.usd,omni.timeline,carb
    from omni.physx import get_physx_scene_query_interface
    from pxr import UsdGeom,UsdPhysics,UsdLux,Gf
    ctx=omni.usd.get_context();ctx.open_stage(str(Path(a.station_usd).resolve()))
    for _ in range(20):app.update()
    stage=ctx.get_stage();scene=UsdPhysics.Scene.Define(stage,'/PhysicsScene');scene.CreateGravityMagnitudeAttr(0)
    cube=UsdGeom.Cube.Define(stage,'/QueryProbe');cube.CreateSizeAttr(.2)
    pos=cube.AddTranslateOp();pos.Set(Gf.Vec3d(100,100,100));UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    omni.timeline.get_timeline_interface().play()
    for _ in range(15):app.update()
    def query(center):
        hits=[]
        def callback(hit):hits.append(str(hit.collision));return True
        count=get_physx_scene_query_interface().overlap_sphere(.02,carb.Float3(*center),callback,False)
        return {'count':count,'colliders':hits}
    inside=query((100,100,100));clear=query((101,100,100))
    pos.Set(Gf.Vec3d(102,100,100))
    for _ in range(5):app.update()
    old=query((100,100,100));moved=query((102,100,100))
    passed=any('/QueryProbe' in x for x in inside['colliders']) and clear['count']==0 and old['count']==0 and any('/QueryProbe' in x for x in moved['colliders'])
    stage.RemovePrim('/QueryProbe')
    dome=UsdLux.DomeLight.Define(stage,'/Light');dome.CreateIntensityAttr(1600)
    camera=UsdGeom.Camera.Define(stage,'/Camera');camera.CreateFocalLengthAttr(22)
    camera.CreateHorizontalApertureAttr(36);camera.CreateVerticalApertureAttr(20.25)
    look=Gf.Matrix4d();look.SetLookAt(Gf.Vec3d(6,-6,4),Gf.Vec3d(1.5,0,.5),Gf.Vec3d(0,0,1));camera.AddTransformOp().Set(look.GetInverse())
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    viewport=get_active_viewport();viewport.camera_path='/Camera'
    for _ in range(30):app.update()
    capture_viewport_to_file(viewport,str(out/'station_visual.png'))
    for _ in range(30):app.update()
    stage.Flatten().Export(str(out/'station_flattened.usdc'))
    report={'status':'PASSED' if passed else 'FAILED','query':'PhysX overlap_sphere',
        'inside':inside,'clear':clear,'after_move_old':old,'after_move_new':moved,
        'scope':'known-collision/noncollision/refresh regression only; vehicle geometry visual only',
        'vehicle_collider_status':'NOT_CREATED_UNVERIFIED_LOD','minimum_clearance':'UNAVAILABLE',
        'industrial_success':False,'simulator_version':Path('/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/VERSION').read_text().strip()}
    (out/'validation.json').write_text(json.dumps(report,indent=2));print(report,flush=True)
except Exception:
    err=traceback.format_exc();(out/'error.txt').write_text(err);raise
finally:app.close()
