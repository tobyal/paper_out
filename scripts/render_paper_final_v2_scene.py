"""Render the unchanged car meshes in common CAD C for the final M1 revision.

No planning, robot posing, timeline playback, or physics stepping. Paths are
projected as vector annotations by paper_final_v2.py from the recorded camera.
"""
import argparse
import asyncio
import fcntl
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import traceback
import numpy as np
from paper_final_v2_data import ROOT,load_assigned_references,sha

p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--gpu',type=int,default=0);a=p.parse_args()
out=a.output.resolve();assert not out.exists(),out;out.mkdir(parents=True)
curves,path_report=load_assigned_references()
(out/'reference_path_audit.json').write_text(json.dumps(path_report,indent=2))
lock=(ROOT/'results/.isaac_replay.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':2200,'height':1100,'active_gpu':a.gpu,'physics_gpu':a.gpu,'multi_gpu':False});status=1
try:
    import omni.usd,omni.timeline,carb
    from pxr import Usd,UsdGeom,UsdShade,Gf,Sdf
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    source=ROOT/'results/v4/validation/R11_W002/isaac/scene.usda';source_hash=sha(source)
    context=omni.usd.get_context();context.open_stage(str(source))
    for _ in range(30):app.update()
    omni.timeline.get_timeline_interface().stop()
    stage=context.get_stage();stage.SetEditTarget(stage.GetSessionLayer());root=stage.GetDefaultPrim()
    def digest():
        h=hashlib.sha256();n=0
        for prim in Usd.PrimRange.Stage(stage,Usd.TraverseInstanceProxies()):
            if not prim.IsA(UsdGeom.Mesh):continue
            mesh=UsdGeom.Mesh(prim);h.update(str(prim.GetPath()).encode());n+=1
            for attr in [mesh.GetPointsAttr(),mesh.GetFaceVertexCountsAttr(),mesh.GetFaceVertexIndicesAttr()]:h.update(np.asarray(attr.Get()).tobytes())
        return dict(sha256=h.hexdigest(),mesh_count=n)
    before=digest();assert before['mesh_count']==17;print('GEOMETRY CHECKED',before,flush=True)
    UsdGeom.Imageable(root).MakeInvisible()
    target=stage.GetPrimAtPath('/NominalTarget')
    if target.IsValid():UsdGeom.Imageable(target).MakeInvisible()
    station=stage.GetPrimAtPath('/StationNominal');x=UsdGeom.Xformable(station);x.ClearXformOpOrder();x.AddTransformOp(opSuffix='paperCommonC').Set(Gf.Matrix4d(1))
    mat=UsdShade.Material.Define(stage,'/PaperCarMaterial');shader=UsdShade.Shader.Define(stage,'/PaperCarMaterial/Shader');shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.60,.64,.67));shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.8)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
    cloud=[];cache=UsdGeom.XformCache()
    for prim in stage.Traverse():
        if str(prim.GetPath()).startswith('/StationNominal/'):
            UsdShade.MaterialBindingAPI.Apply(prim).UnbindAllBindings()
            if prim.IsA(UsdGeom.Mesh):
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat,bindingStrength=UsdShade.Tokens.strongerThanDescendants)
                pts=np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get());T=np.array(cache.GetLocalToWorldTransform(prim)).T
                cloud.append(pts@T[:3,:3].T+T[:3,3])
    assert len(cloud)==3
    mesh_cloud=np.concatenate(cloud);cloud=np.concatenate(cloud+[c['xyz'] for c in curves]);center0=(cloud.min(0)+cloud.max(0))/2
    carb.settings.get_settings().set('/persistent/app/viewport/displayOptions',0)
    viewport=get_active_viewport();viewport.resolution=(2200,1100)
    records=[]
    for name,direction,world_up in [('oblique',[-1.15,-1.45,1.75],[0,0,1]),('top',[0,0,1],[0,1,0])]:
        print('FITTING CAMERA',name,'points',len(cloud),flush=True)
        direction=np.array(direction,float);direction/=np.linalg.norm(direction);up0=np.array(world_up,float)
        right=np.cross(-direction,up0);right/=np.linalg.norm(right);up=np.cross(direction,right)
        center=center0.copy();tan_h=18/35;tan_v=9/35
        uvz=np.column_stack(((cloud-center)@right,(cloud-center)@up,(cloud-center)@direction))
        distance=float(max(np.max(uvz[:,2]+abs(uvz[:,0])/(tan_h*.92)),np.max(uvz[:,2]+abs(uvz[:,1])/(tan_v*.89))))
        shift=np.zeros(2)
        for _ in range(30):
            uv=(uvz[:,:2]-shift)/(distance-uvz[:,2,None])/np.array([tan_h,tan_v])
            mn=uv.min(0);mx=uv.max(0);mid=(mn+mx)/2;shift+=mid*distance*np.array([tan_h,tan_v])
            factor=max((mx-mn)/np.array([1.84,1.78]));distance=max(float(uvz[:,2].max()+.5),distance*factor)
            if abs(factor-1)<1e-4 and max(abs(mid))<1e-4:break
        center+=shift[0]*right+shift[1]*up;eye=center+direction*distance
        camera=UsdGeom.Camera.Define(stage,'/PaperCarCamera');camera.CreateFocalLengthAttr(35);camera.CreateHorizontalApertureAttr(36);camera.CreateVerticalApertureAttr(18)
        look=Gf.Matrix4d();look.SetLookAt(Gf.Vec3d(*eye),Gf.Vec3d(*center),Gf.Vec3d(*world_up));xf=UsdGeom.Xformable(camera);xf.ClearXformOpOrder();xf.AddTransformOp().Set(look.GetInverse());viewport.camera_path='/PaperCarCamera'
        print('SETTLING',name,flush=True)
        pending=asyncio.ensure_future(viewport.wait_for_rendered_frames(48));deadline=time.monotonic()+180
        while not pending.done():
            if time.monotonic()>deadline:raise TimeoutError('settling '+name)
            app.update()
        pending.result();file=out/(name+'.png');print('CAPTURING',file,flush=True)
        capture=capture_viewport_to_file(viewport,str(file));pending=asyncio.ensure_future(capture.wait_for_result(completion_frames=30));deadline=time.monotonic()+180
        while not pending.done():
            if time.monotonic()>deadline:raise TimeoutError(name)
            app.update()
        pending.result()
        while not file.exists() or file.stat().st_size==0:
            if time.monotonic()>deadline:raise TimeoutError('file '+name)
            app.update()
        records.append(dict(key=name,image=file.name,image_sha256=sha(file),camera_eye=eye.tolist(),camera_center=center.tolist(),
            camera_direction=direction.tolist(),camera_right=right.tolist(),camera_up=up.tolist(),tan_half_fov=[tan_h,tan_v],render_resolution=[2200,1100]))
    assert before==digest() and sha(source)==source_hash
    report=dict(status='PASSED',script_sha256=sha(__file__),source_scene=source.relative_to(ROOT).as_posix(),source_scene_sha256=source_hash,
        scope='Illustration only: existing car meshes in C, session-layer visibility/material/camera changes; no new simulation experiment',
        reference_path_audit_sha256=sha(out/'reference_path_audit.json'),mesh_arrays_before=before,mesh_arrays_after=digest(),
        source_file_unchanged=True,frames=records)
    (out/'render_manifest.json').write_text(json.dumps(report,indent=2));status=0
except Exception:
    error=traceback.format_exc();print(error,flush=True);(out/'FAILED.txt').write_text(error)
finally:
    sys.stdout.flush();sys.stderr.flush();os._exit(status)
