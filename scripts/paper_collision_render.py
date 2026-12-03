"""Collision-audit alternate views from exact saved q; no planning, training, or physics stepping.

Run with Isaac's python.sh, from the project root, --output <new directory>.
Uses a session layer only. Saved CAD, USD, trajectories and simulation records
are never edited. The original validated replay supplies accuracy evidence;
this script supplies camera-consistent illustrations of those commanded nodes.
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

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
from industrial_cppflow.robot import SerialRobot
from industrial_cppflow.geometry import angular_distance,tool_poses

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--output',type=Path,required=True)
p.add_argument('--gpu',type=int,default=0)
p.add_argument('--view',choices=['opposite','top'],required=True)
args=p.parse_args();out=args.output.resolve()
if out.exists():raise FileExistsError('Preserve previous attempts: '+str(out))
out.mkdir(parents=True)

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def rel(path):return Path(path).resolve().relative_to(ROOT).as_posix()
def load(path):
    with np.load(path) as data:return {k:data[k] for k in data.files}

lock=(ROOT/'results/.isaac_replay.lock').open('a')
print('Waiting for exclusive Isaac replay lock',flush=True)
fcntl.flock(lock,fcntl.LOCK_EX)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':1800,'height':1200,'active_gpu':args.gpu,'physics_gpu':args.gpu,'multi_gpu':False})
status=1
try:
    import omni.usd,omni.timeline,carb
    from pxr import Usd,UsdGeom,UsdShade,Gf,Sdf
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    carb.settings.get_settings().set('/persistent/app/viewport/displayOptions',0)
    model=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
    frames=[];scenes=[]
    groups=[
        dict(task='R12_W005',kind='mechanism',scene='results/v3/validation/R12_W005/isaac/scene.usda',base='results/v3/fast_r12_mesh_seed1/R12_W005',audit='results/v3/mesh_seed1_fcl_full'),
        dict(task='R22_W024',kind='mechanism',scene='results/v4/validation/R22_W024/isaac/scene.usda',base='results/v4/cross_station_flow/R22_W024',audit='results/v4/independent_fcl/R22'),
        dict(task='R11_W002',kind='sequence',scene='results/v4/validation/R11_W002/isaac/scene.usda',base='results/v4/validation/R11_W002'),
        dict(task='R22_W024',kind='sequence',scene='results/v4/validation/R22_W024/isaac/scene.usda',base='results/v4/validation/R22_W024')]

    def mesh_digest(stage):
        h=hashlib.sha256();count=0
        for prim in Usd.PrimRange.Stage(stage,Usd.TraverseInstanceProxies()):
            if not prim.IsA(UsdGeom.Mesh):continue
            mesh=UsdGeom.Mesh(prim);h.update(str(prim.GetPath()).encode());count+=1
            for attr in [mesh.GetPointsAttr(),mesh.GetFaceVertexCountsAttr(),mesh.GetFaceVertexIndicesAttr()]:
                h.update(np.asarray(attr.Get()).tobytes())
        return dict(sha256=h.hexdigest(),mesh_count=count)

    for group in groups:
        source_scene=ROOT/group['scene'];scene_hash=sha(source_scene)
        context=omni.usd.get_context();context.open_stage(str(source_scene))
        for _ in range(30):app.update()
        omni.timeline.get_timeline_interface().stop()
        stage=context.get_stage();stage.SetEditTarget(stage.GetSessionLayer())
        before=mesh_digest(stage);root=stage.GetDefaultPrim()
        body_names=list(model.transforms(np.zeros(7))[0])
        bodies={name:next(prim for prim in stage.Traverse() if prim.GetName()==name and prim.IsA(UsdGeom.Xform)) for name in body_names}
        def matrix_set(prim,matrix):
            x=UsdGeom.Xformable(prim);x.ClearXformOpOrder()
            x.AddTransformOp(opSuffix='paperPose').Set(Gf.Matrix4d(np.asarray(matrix).T.tolist()))
        # Clear saved simulation drift above rail_base; all figure states are in B0.
        for prim in [root,stage.GetPrimAtPath(str(root.GetPath())+'/Geometry')]:
            if prim.IsValid():matrix_set(prim,np.eye(4))
        def pose(q):
            matrices=model.transforms(q)[0]
            for name,prim in bodies.items():
                parent=prim.GetParent();parent_matrix=matrices.get(parent.GetName(),np.eye(4))
                matrix_set(prim,np.linalg.inv(parent_matrix)@matrices[name])
            cache=UsdGeom.XformCache();mat=cache.GetLocalToWorldTransform(bodies['flange'])
            quat=mat.ExtractRotationQuat();actual=np.r_[np.array(mat.ExtractTranslation()),quat.GetReal(),list(quat.GetImaginary())]
            expected=model.fk(q)[0]
            pe=float(np.linalg.norm(actual[:3]-expected[:3])*1000)
            re=float(np.rad2deg(angular_distance(actual[None,3:],expected[None,3:]))[0])
            assert pe<1e-6 and re<1e-6,(pe,re)
            return pe,re,actual

        def material(name,color):
            mat=UsdShade.Material.Define(stage,'/PaperLooks/'+name)
            sh=UsdShade.Shader.Define(stage,'/PaperLooks/'+name+'/Shader');sh.CreateIdAttr('UsdPreviewSurface')
            sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
            sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.7)
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface');return mat
        robot_mat=material('Robot',(.085,.22,.36));vehicle_mat=material('Vehicle',(.43,.48,.52));red_mat=material('FCLIntersectingLink',(.65,.035,.045))
        # Imported ancestor/subset bindings can override a mesh's display color.
        # Clear visualization bindings in the session layer, then bind per mesh.
        for prim in stage.Traverse():
            if str(prim.GetPath()).startswith(str(root.GetPath())) or str(prim.GetPath()).startswith('/StationNominal'):
                UsdShade.MaterialBindingAPI.Apply(prim).UnbindAllBindings()
        robot_meshes=[]
        for prim in stage.Traverse():
            if not (prim.IsA(UsdGeom.Mesh) or prim.IsInstance()):continue
            if str(prim.GetPath()).startswith(str(root.GetPath())+'/'):
                parent=prim
                while parent.IsValid() and parent.GetName() not in bodies:parent=parent.GetParent()
                robot_meshes.append((prim,parent.GetName() if parent.IsValid() else ''))
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(robot_mat,bindingStrength=UsdShade.Tokens.strongerThanDescendants)
            elif str(prim.GetPath()).startswith('/StationNominal/'):
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(vehicle_mat,bindingStrength=UsdShade.Tokens.strongerThanDescendants)
        assert len(robot_meshes)>0,'Robot visuals are instance roots, not directly traversable meshes'
        entries=[]
        if group['kind']=='mechanism':
            audit=json.loads((ROOT/group['audit']/'validation.json').read_text())
            pair_data=[]
            # Capture the unhighlighted solution first; avoid temporal color history
            # from the diagnostic red link in the subsequent comparison frame.
            for variant in ['mesh_on','mesh_off']:
                file=ROOT/group['base']/variant/'path.npz';data=load(file);n=len(data['q']);i=n//2
                matches=[(j,r) for j,r in enumerate(audit['results']) if r['reference_sha256']==sha(file)]
                assert matches
                j,record=matches[0]
                samples_file=ROOT/group['audit']/('samples_'+str(j+1)+'.json');samples=json.loads(samples_file.read_text())
                assert len(samples)==n and int(samples[i]['sample_id'])==i
                intersecting=sorted(set(pair[0] for pair in samples[i]['environment_pairs']))
                if variant=='mesh_off':assert intersecting==['link_4'] and record['environment_colliding_states']==n
                else:assert not intersecting and record['environment_colliding_states']==0
                entries.append(dict(key=group['task']+'_'+variant,path=file,data=data,index=i,highlight=intersecting,
                    fcl_audit_sha256=sha(ROOT/group['audit']/'validation.json'),fcl_samples_sha256=sha(samples_file),fcl_sample=samples[i],environment_colliding_states=record['environment_colliding_states']))
                pair_data.append(data)
            for key in ['target','T_C_B0','T_C_O','T_F_TCP']:assert np.array_equal(pair_data[0][key],pair_data[1][key]),key
        else:
            file=ROOT/group['base']/'dense/reference.npz';data=load(file);n=len(data['q'])
            measured=load(ROOT/group['base']/'isaac/measurements.npz')
            assert np.array_equal(data['q'],measured['q']) and np.array_equal(data['poses'],measured['reference'])
            selected=[('kinematics',n//2)] if group['kind']=='kinematics' else [('start',0),('middle',n//2),('end',n-1)]
            for phase,i in selected:
                entries.append(dict(key=group['task']+'_'+phase,path=file,data=data,index=i,highlight=[]))

        # The source scene supplies identical geometry; replace only the reference
        # curve with the selected file's exact nominal TCP positions.
        data=entries[0]['data'];target=data['nominal_tcp_target'] if 'nominal_tcp_target' in data else tool_poses(data['target'],data['T_F_TCP'])
        matrix_set(stage.GetPrimAtPath('/StationNominal'),np.linalg.inv(data['T_C_B0']))
        curve=UsdGeom.BasisCurves.Define(stage,'/NominalTarget')
        curve.CreateTypeAttr('linear');curve.CreateCurveVertexCountsAttr([len(target)])
        curve.CreatePointsAttr([Gf.Vec3f(*map(float,p[:3])) for p in target])
        curve.CreateWidthsAttr([.009]);curve.SetWidthsInterpolation('constant');curve.CreateDisplayColorAttr([Gf.Vec3f(0,.9,.9)])
        # Nominal TCP offset is an annotation line, never a fabricated tool mesh.
        indicator=UsdGeom.BasisCurves(stage.GetPrimAtPath(str(bodies['flange'].GetPath())+'/NominalOffsetIndicator'))
        if indicator:
            indicator.CreatePointsAttr([Gf.Vec3f(0,0,0),Gf.Vec3f(*map(float,data['T_F_TCP'][:3,3]))])
            indicator.CreateWidthsAttr([.005]);indicator.CreateDisplayColorAttr([Gf.Vec3f(.3,.3,.3)])
        if group['kind']=='kinematics':
            UsdGeom.Imageable(stage.GetPrimAtPath('/StationNominal')).MakeInvisible()
            UsdGeom.Imageable(stage.GetPrimAtPath('/NominalTarget')).MakeInvisible()
        world_points=[]
        for e in entries:
            pose(e['data']['q'][e['index']]);cache=UsdGeom.XformCache()
            for prim in Usd.PrimRange.Stage(stage,Usd.TraverseInstanceProxies()):
                if not prim.IsA(UsdGeom.Mesh):continue
                if not (str(prim.GetPath()).startswith(str(root.GetPath())+'/') or str(prim.GetPath()).startswith('/StationNominal/')):continue
                imageable=UsdGeom.Imageable(prim)
                if imageable.ComputeVisibility()==UsdGeom.Tokens.invisible or imageable.ComputePurpose()==UsdGeom.Tokens.guide:continue
                pts=np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get(),dtype=float)
                transform=np.array(cache.GetLocalToWorldTransform(prim)).T
                world_points.append(pts@transform[:3,:3].T+transform[:3,3])
        cloud=np.concatenate(world_points,axis=0)
        low=cloud.min(axis=0);high=cloud.max(axis=0);center=(low+high)/2
        # One camera for every state in a comparison. Fit projected bounds,
        # not an axis-aligned world box, to avoid empty space above the robot.
        direction=np.array([1.2,1.8,1.4]) if group['task'].startswith('R1') else np.array([1.2,-1.8,1.4])
        if group['kind']=='kinematics':direction=np.array([1.6,1.8,1.1])
        if args.view=='opposite':direction[:2]*=-1;direction[2]=1.2
        else:direction=np.array([.001,0.,1.])
        direction/=np.linalg.norm(direction)
        right=np.cross(-direction,np.array([0,0,1.]));right/=np.linalg.norm(right)
        up=np.cross(direction,right)
        focal=35.;tan_h=18/focal;tan_v=12/focal
        uvz=np.column_stack(((cloud-center)@right,(cloud-center)@up,(cloud-center)@direction))
        distance=float(max(np.max(uvz[:,2]+abs(uvz[:,0])/(tan_h*.9)),np.max(uvz[:,2]+abs(uvz[:,1])/(tan_v*.9))))
        shift=np.zeros(2)
        for _ in range(25):
            depth=distance-uvz[:,2]
            uv=(uvz[:,:2]-shift)/depth[:,None]/np.array([tan_h,tan_v])
            mn=uv.min(0);mx=uv.max(0);mid=(mn+mx)/2
            shift+=mid*distance*np.array([tan_h,tan_v])
            factor=max((mx-mn)/(2*.90))
            distance=max(float(uvz[:,2].max()+.5),distance*factor)
            if abs(factor-1)<1e-4 and max(abs(mid))<1e-4:break
        center=center+shift[0]*right+shift[1]*up
        camera=UsdGeom.Camera.Define(stage,'/PaperCamera');camera.CreateFocalLengthAttr(focal)
        camera.CreateHorizontalApertureAttr(36);camera.CreateVerticalApertureAttr(24)
        eye=center+direction*distance;look=Gf.Matrix4d();look.SetLookAt(Gf.Vec3d(*eye),Gf.Vec3d(*center),Gf.Vec3d(0,0,1))
        camera_x=UsdGeom.Xformable(camera);camera_x.ClearXformOpOrder();camera_x.AddTransformOp().Set(look.GetInverse())
        viewport=get_active_viewport();viewport.camera_path='/PaperCamera'
        for e in entries:
            q=e['data']['q'][e['index']];pe,re,actual=pose(q)
            saved_actual=e['data']['poses'][e['index']] if group['kind']!='mechanism' else e['data']['actual'][e['index']]
            saved_diff=float(np.linalg.norm(actual[:3]-saved_actual[:3])*1000)
            saved_rot=float(np.rad2deg(angular_distance(actual[None,3:],saved_actual[None,3:]))[0]);assert saved_diff<.05 and saved_rot<.05
            for prim,body in robot_meshes:UsdShade.MaterialBindingAPI.Apply(prim).Bind(red_mat if body in e['highlight'] else robot_mat,bindingStrength=UsdShade.Tokens.strongerThanDescendants)
            # App ticks do not guarantee completed GPU frames. Wait explicitly
            # for rendered frames after pose/material changes before capture.
            settled=asyncio.ensure_future(viewport.wait_for_rendered_frames(48))
            settle_deadline=time.monotonic()+180
            while not settled.done():
                if time.monotonic()>settle_deadline:raise TimeoutError('Render settling '+e['key'])
                app.update()
            settled.result()
            # Assert that app updates did not run physics or move the commanded state.
            mat=UsdGeom.XformCache().GetLocalToWorldTransform(bodies['flange'])
            assert np.linalg.norm(np.array(mat.ExtractTranslation())-actual[:3])<1e-9
            file=out/(e['key']+'.png');print('CAPTURING '+str(file),flush=True)
            capture=capture_viewport_to_file(viewport,str(file))
            pending=asyncio.ensure_future(capture.wait_for_result(completion_frames=30));deadline=time.monotonic()+180
            while not pending.done():
                if time.monotonic()>deadline:raise TimeoutError(str(file))
                app.update()
            pending.result()
            while not file.is_file() or file.stat().st_size==0:
                if time.monotonic()>deadline:raise TimeoutError('PNG not committed '+str(file))
                app.update()
            record=dict(key=e['key'],source_scene=group['scene'],source_scene_sha256=scene_hash,source_npz=rel(e['path']),source_npz_sha256=sha(e['path']),
                sample_index=e['index'],sample_count=len(e['data']['q']),q_sha256=hashlib.sha256(q.tobytes()).hexdigest(),
                usd_fk_position_difference_mm=pe,usd_fk_rotation_difference_deg=re,saved_pose_difference_mm=saved_diff,saved_pose_difference_deg=saved_rot,
                image=file.name,image_sha256=sha(file),camera_eye=eye.tolist(),camera_center=center.tolist(),camera_right=right.tolist(),camera_up=up.tolist(),camera_direction=direction.tolist(),
                tan_half_fov=[tan_h,tan_v],render_resolution=[1800,1200],kind=group['kind'],highlighted_links=e['highlight'])
            if 'fcl_sample' in e:
                for k in ['fcl_audit_sha256','fcl_samples_sha256','fcl_sample','environment_colliding_states']:record[k]=e[k]
            frames.append(record);print('FRAME '+json.dumps(record),flush=True)
            (out/'partial_manifest.json').write_text(json.dumps(frames,indent=2))
        after=mesh_digest(stage);assert before==after and sha(source_scene)==scene_hash
        scenes.append(dict(scene=group['scene'],kind=group['kind'],mesh_arrays_before=before,mesh_arrays_after=after,source_file_unchanged=True))
    report=dict(status='PASSED',view=args.view,scope='Private nominal kinematic illustrations; no new physical/dynamic validation',
        script_sha256=sha(__file__),urdf_sha256=sha(ROOT/'assets/assumption_robot/robot.urdf'),
        changes='Session-layer link transforms from exact saved q; visualization materials, cameras, TCP annotation curves only. Mesh point/topology arrays unchanged.',
        selection_rule='Mechanism: floor(N/2), both variants. Sequence: 0, floor(N/2), N-1. Kinematics diagram: R11_W002 dense floor(N/2).' ,frames=frames,scenes=scenes)
    (out/'render_manifest.json').write_text(json.dumps(report,indent=2));status=0
except Exception:
    error=traceback.format_exc();print(error,flush=True);(out/'FAILED.txt').write_text(error)
finally:
    # Known Kit teardown hang: outputs and exceptions are flushed before exit.
    sys.stdout.flush();sys.stderr.flush();os._exit(status)
