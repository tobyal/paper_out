"""Actual headless simulator smoke test; not industrial trajectory validation."""
import argparse
import json
from pathlib import Path
parser=argparse.ArgumentParser()
parser.add_argument('--output-root',required=True)
args=parser.parse_args()
out=Path(args.output_root);out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':640,'height':480,'active_gpu':0,'physics_gpu':0,'multi_gpu':False})
try:
    import omni.usd
    from pxr import UsdGeom,UsdPhysics,Gf
    context=omni.usd.get_context()
    context.new_stage()
    stage=context.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    world=UsdGeom.Xform.Define(stage,'/World');stage.SetDefaultPrim(world.GetPrim())
    scene=UsdPhysics.Scene.Define(stage,'/World/PhysicsScene')
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1));scene.CreateGravityMagnitudeAttr(9.81)
    cube=UsdGeom.Cube.Define(stage,'/World/TestCube');cube.CreateSizeAttr(.1)
    cube.AddTranslateOp().Set(Gf.Vec3d(0,0,.5))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    for _ in range(30):app.update()
    matrix=UsdGeom.XformCache().GetLocalToWorldTransform(cube.GetPrim())
    stage.GetRootLayer().Export(str(out/'smoke.usda'))
    report={'status':'PASSED','scope':'headless_app_stage_asset_loading_only',
            'cube_world_translation_m':list(matrix.ExtractTranslation()),
            'collision_api_authored':cube.GetPrim().HasAPI(UsdPhysics.CollisionAPI),
            'collision_query_validated':False,'industrial_validation':'NOT_RUN'}
    (out/'validation.json').write_text(json.dumps(report,indent=2))
    print('ISAAC_SMOKE_RESULT',json.dumps(report),flush=True)
finally:
    app.close()
