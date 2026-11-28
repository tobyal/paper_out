"""Render clearer views of saved, validated Isaac states; geometry stays fixed.

Only materials and cameras change. Checks the loaded flange transform against
the previously measured final state before producing private CAD screenshots.
"""
import argparse,json,hashlib,traceback
from pathlib import Path
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--tasks',nargs='+',required=True);p.add_argument('--output-tag',default='paper_views');a=p.parse_args()
import fcntl
lock=Path('results/.isaac_replay.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':1600,'height':1000,'active_gpu':0,'physics_gpu':0,'multi_gpu':False})
try:
    import omni.usd,omni.timeline
    from pxr import Usd,UsdGeom,UsdShade,Gf,Sdf
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    import asyncio,time
    records=[]
    for task in a.tasks:
        run=Path('results/v4/validation')/task/'isaac';out=run/a.output_tag
        if out.exists():raise FileExistsError(out)
        out.mkdir();context=omni.usd.get_context();context.open_stage(str((run/'scene.usda').resolve()))
        for _ in range(25):app.update()
        stage=context.get_stage();root=stage.GetDefaultPrim()
        flange=next(prim for prim in stage.Traverse() if prim.GetName()=='flange')
        matrix=UsdGeom.XformCache().GetLocalToWorldTransform(flange);xyz=np.array(matrix.ExtractTranslation())
        quat=matrix.ExtractRotationQuat();q=np.r_[quat.GetReal(),list(quat.GetImaginary())];q/=np.linalg.norm(q)
        with np.load(run/'measurements.npz') as data:reference=data['actual'][-1]
        r=reference[3:]/np.linalg.norm(reference[3:]);r*=1 if np.dot(q,r)>=0 else -1
        pos=float(np.linalg.norm(xyz-reference[:3])*1000);rot=float(np.rad2deg(4*np.arctan2(np.linalg.norm(q-r),np.linalg.norm(q+r))))
        if pos>.05 or rot>.05:raise ValueError('Saved USD state differs from measured state')
        def material(name,color):
            mat=UsdShade.Material.Define(stage,'/PaperLooks/'+name)
            shader=UsdShade.Shader.Define(stage,'/PaperLooks/'+name+'/Shader');shader.CreateIdAttr('UsdPreviewSurface')
            shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
            shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.65)
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface');return mat
        UsdShade.MaterialBindingAPI.Apply(root).Bind(material('RobotOrange',(.8,.19,.035)),bindingStrength=UsdShade.Tokens.strongerThanDescendants)
        station=stage.GetPrimAtPath('/StationNominal')
        UsdShade.MaterialBindingAPI.Apply(station).Bind(material('VehicleGray',(.28,.36,.43)),bindingStrength=UsdShade.Tokens.strongerThanDescendants)
        bounds=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render,UsdGeom.Tokens.proxy]).ComputeWorldBound(root).ComputeAlignedRange()
        low=np.array(bounds.GetMin());high=np.array(bounds.GetMax());center=(low+high)/2;distance=max(5.,float(np.linalg.norm(high-low)*1.6))
        camera=UsdGeom.Camera.Define(stage,'/PaperCamera');camera.CreateFocalLengthAttr(35)
        camera.CreateHorizontalApertureAttr(36);camera.CreateVerticalApertureAttr(22.5)
        viewport=get_active_viewport();viewport.camera_path='/PaperCamera';images=[]
        for index,direction in enumerate([(1.2,1.6,.8),(-1.2,1.6,.8),(1.2,-1.6,.8)]):
            d=np.asarray(direction);eye=center+d/np.linalg.norm(d)*distance
            look=Gf.Matrix4d();look.SetLookAt(Gf.Vec3d(*eye),Gf.Vec3d(*center),Gf.Vec3d(0,0,1))
            xform=UsdGeom.Xformable(camera);xform.ClearXformOpOrder();xform.AddTransformOp().Set(look.GetInverse())
            for _ in range(15):app.update()
            file=out/('view_'+str(index)+'.png');capture=capture_viewport_to_file(viewport,str(file.resolve()))
            pending=asyncio.ensure_future(capture.wait_for_result(completion_frames=30));deadline=time.monotonic()+45
            while not pending.done():
                if time.monotonic()>deadline:raise TimeoutError(str(file))
                app.update()
            pending.result()
            # Capture completion can precede the asynchronous PNG temp-file
            # rename. Keep Kit alive until the committed image is available.
            while not file.is_file() or file.stat().st_size==0:
                if time.monotonic()>deadline:raise TimeoutError('PNG not committed: '+str(file))
                app.update()
            images.append(dict(path=file.name,sha256=hashlib.sha256(file.read_bytes()).hexdigest()))
        record=dict(task_id=task,source_scene_sha256=hashlib.sha256((run/'scene.usda').read_bytes()).hexdigest(),
            measured_final_pose_position_difference_mm=pos,measured_final_pose_rotation_difference_deg=rot,
            changes='camera and visualization-only material colors; no geometry, reference path or joint state changed',images=images)
        (out/'render_identity.json').write_text(json.dumps(record,indent=2));records.append(record);print(record,flush=True)
except Exception:
    import time
    error=traceback.format_exc();print(error,flush=True)
    Path('results/v4/logs/render_error_'+str(time.time_ns())+'.txt').write_text(error)
finally:
    import os,sys
    sys.stdout.flush();sys.stderr.flush();os._exit(0 if 'records' in locals() and len(records)==len(a.tasks) else 1)
