"""V5.5 sequential Isaac replay, adapted from the frozen V5 batch runner.

The gun uses the same fixed CAD-to-flange registration as the FCL checks.
Each task commits commands, original-target TCP errors, USD and source identities.
"""
import argparse,json,time,traceback,hashlib,os,sys
from pathlib import Path
import numpy as np
from v62_timing import Span, flush, mark
p=argparse.ArgumentParser();p.add_argument('--queue',required=True);p.add_argument('--session',required=True);a=p.parse_args()
ROOT=Path(__file__).resolve().parents[1];queue_path=Path(a.queue);session=Path(a.session).resolve();session.mkdir(parents=True,exist_ok=True)
source=Path(__file__).read_bytes();source_sha=hashlib.sha256(source).hexdigest();(session/'implementation.py').write_bytes(source)
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
def write(p,d):Path(p).parent.mkdir(parents=True,exist_ok=True);Path(p).write_text(json.dumps(d,indent=2))
def angle(x,y):
    x=x/np.linalg.norm(x,axis=1,keepdims=True);y=y/np.linalg.norm(y,axis=1,keepdims=True);y=y*np.where((x*y).sum(1)<0,-1,1)[:,None]
    return np.rad2deg(4*np.arctan2(np.linalg.norm(x-y,axis=1),np.linalg.norm(x+y,axis=1)))
import fcntl
lock=(ROOT/'results/.isaac_replay.lock').open('w')
with Span(None, "batch", "isaac_lock", role="wait"):
    fcntl.flock(lock,fcntl.LOCK_EX)
setup_timing=Span(None, "batch", "isaac_setup")
from isaacsim import SimulationApp
app=SimulationApp(dict(headless=True,width=1280,height=720,active_gpu=0,physics_gpu=0,multi_gpu=False))
failed=False;ledger=[]
try:
    import omni.kit.app,omni.usd,omni.timeline,carb
    from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema,Gf,UsdLux
    manager=omni.kit.app.get_app().get_extension_manager();manager.set_extension_enabled_immediate('omni.scene.optimizer.core',True);manager.set_extension_enabled_immediate('isaacsim.robot.schema',True)
    from isaacsim.asset.importer.urdf.impl import URDFImporter,URDFImporterConfig
    urdf=ROOT/'assets/assumption_robot/robot.urdf'
    cfg=URDFImporterConfig(urdf_path=str(urdf),usd_path=str(session/'imported'),merge_fixed_joints=False,fix_base=True,collision_from_visuals=False,allow_self_collision=False,joint_target_type='none')
    asset=URDFImporter(cfg).import_urdf();assert asset
    context=omni.usd.get_context();context.open_stage(asset)
    for _ in range(20):app.update()
    stage=context.get_stage();UsdGeom.SetStageMetersPerUnit(stage,1.);UsdGeom.SetStageUpAxis(stage,'Z')
    UsdPhysics.Scene.Define(stage,'/PhysicsScene').CreateGravityMagnitudeAttr(0.)
    roots=[]
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):roots.append(str(prim.GetPath()))
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)
    assert len(roots)==1;rail=stage.GetPrimAtPath(roots[0]);UsdPhysics.RigidBodyAPI.Apply(rail);PhysxSchema.PhysxRigidBodyAPI.Apply(rail).CreateDisableGravityAttr(True)
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.Joint) and prim.GetName()=='external_axis':UsdPhysics.Joint(prim).GetBody0Rel().SetTargets([rail.GetPath()])
        if prim.IsA(UsdPhysics.FixedJoint) and prim.GetName()=='fix_base_joint':UsdPhysics.Joint(prim).GetBody1Rel().SetTargets([rail.GetPath()])
    stage.Flatten().Export(str(session/'scene_before_physics.usda'))
    from isaacsim.core.experimental.prims import Articulation
    robot=Articulation(str(stage.GetDefaultPrim().GetPath()));flanges=[p for p in stage.Traverse() if p.GetName()=='flange'];assert len(flanges)==1;flange=flanges[0]
    assembly=np.load(ROOT/"results/v55/isaac_gun.npz")
    registration=assembly["registration"]
    V=assembly["vertices_m"];F=assembly["triangles"]
    assert F.shape==(104377,3)
    gun=UsdGeom.Mesh.Define(stage,str(flange.GetPath())+"/WholeGun")
    gun.CreatePointsAttr([Gf.Vec3f(*map(float,v)) for v in V])
    gun.CreateFaceVertexCountsAttr([3]*len(F))
    gun.CreateFaceVertexIndicesAttr(F.reshape(-1).tolist())
    gun.CreateSubdivisionSchemeAttr("none")
    gun.CreateDisplayColorAttr([Gf.Vec3f(.7,.43,.12)])
    gun.CreateDoubleSidedAttr(True)
    gun.AddTransformOp().Set(Gf.Matrix4d(registration.T.tolist()))
    gun_prim=gun.GetPrim()
    carb.settings.get_settings().set('/physics/updateToUsd',True);omni.timeline.get_timeline_interface().play()
    for _ in range(10):app.update()
    station=UsdGeom.Xform.Define(stage,'/StationNominal');station.GetPrim().GetReferences().AddReference(str(ROOT/'assets/station_debug/station_visual.usda'));station_op=station.AddTransformOp()
    UsdLux.DomeLight.Define(stage,'/Light').CreateIntensityAttr(1500)
    camera=UsdGeom.Camera.Define(stage,'/Camera');camera.CreateFocalLengthAttr(22);camera.CreateHorizontalApertureAttr(36);camera.CreateVerticalApertureAttr(20.25)
    look=Gf.Matrix4d();look.SetLookAt(Gf.Vec3d(6,-8,4.4),Gf.Vec3d(1,-1,.4),Gf.Vec3d(0,0,1));camera.AddTransformOp().Set(look.GetInverse())
    curve=UsdGeom.BasisCurves.Define(stage,'/NominalTarget');curve.CreateTypeAttr('linear');curve.CreateWidthsAttr([.004]);curve.SetWidthsInterpolation('constant');curve.CreateDisplayColorAttr([Gf.Vec3f(0,1,1)])
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    viewport=get_active_viewport();viewport.camera_path='/Camera'
    def capture(filename):
        import asyncio
        pending=asyncio.ensure_future(capture_viewport_to_file(viewport,str(filename)).wait_for_result());deadline=time.monotonic()+45
        while not pending.done():
            if time.monotonic()>deadline:raise TimeoutError(str(filename))
            app.update()
        pending.result()
    for _ in range(20):app.update()
    setup_timing.finish()
    flush()
    done=set()
    while True:
        queue=read(queue_path)
        for task in queue['tasks']:
            key=task['task']
            if key in done:continue
            reference=ROOT/task['reference'];out=ROOT/task['output'];digest=sha(reference);assert digest==task['reference_sha256']
            if (out/'validation.json').exists():
                old=read(out/'validation.json');assert old['reference_sha256']==digest and old['source_sha256']==source_sha
                done.add(key);continue
            if out.exists() and any(out.iterdir()):raise FileExistsError('Partial task preserved: '+str(out))
            phase=task.get("trace_stage", "simulation")
            replay=Span(key, phase, "isaac_replay", role="envelope",
                        queued=task.get("queued_mono_ns"), key=task.get("trace_key"), sha256=digest)
            out.mkdir(parents=True,exist_ok=True);ref=np.load(reference);indices=[robot.dof_names.index(n) for n in ref['joint_names'].tolist()]
            assert len(indices)==7
            tool=ref['T_F_TCP']
            assert np.allclose(tool[:3,:3].T@tool[:3,:3],np.eye(3)) and np.linalg.det(tool[:3,:3])>0
            # Gf stores row-vector transforms. Use the transpose of the column-vector tool.
            qtool=Gf.Matrix4d(tool.T.tolist()).ExtractRotationQuat()
            local=np.r_[qtool.GetReal(),list(qtool.GetImaginary())]
            local=local/np.linalg.norm(local)
            station_op.Set(Gf.Matrix4d(np.linalg.inv(ref['T_C_B0']).T.tolist()))
            tcp=ref['nominal_tcp_target'];curve.CreateCurveVertexCountsAttr([len(tcp)]);curve.CreatePointsAttr([Gf.Vec3f(*map(float,p[:3])) for p in tcp])
            if "distance_mm" in ref:
                assert len(ref["distance_mm"])==len(ref["q"])
                offsets=tool[:3,3]+(ref["distance_mm"][:,None]-180.)*.001*tool[:3,2]
            else:
                offsets=np.broadcast_to(tool[:3,3],(len(ref["q"]),3))
            original_tcp=ref["original_tcp_target"] if "original_tcp_target" in ref else tcp
            if task.get("capture_stride",0):
                focus=Gf.Vec3d(*map(float,tcp[len(tcp)//2,:3]))
                eye=focus+Gf.Vec3d(2.0,-3.2 if focus[1]<0 else 3.2,1.65)
                camera.GetOrderedXformOps()[0].Set(Gf.Matrix4d().SetLookAt(eye,focus,Gf.Vec3d(0,0,1)).GetInverse())
            stride=task.get('capture_stride',0)
            if stride:(out/'frames').mkdir()
            measured=[];gun_world=[];started=time.perf_counter();print('ISAAC START',key,len(ref['q']),flush=True)
            steps=Span(key, phase, "isaac_kinematic_steps", states=len(ref["q"]))
            for i,q in enumerate(ref['q']):
                robot.set_dof_positions(q[None],dof_indices=indices);robot.set_dof_velocities(np.zeros((1,len(q))),dof_indices=indices);app.update()
                cache=UsdGeom.XformCache()
                matrix=cache.GetLocalToWorldTransform(flange)
                world=cache.GetLocalToWorldTransform(gun_prim)
                assert np.max(np.abs(np.array(world).T-np.array(matrix).T@registration))<1e-6
                gun_world.append(np.array(world).T)
                xyz=matrix.ExtractTranslation();quat=matrix.ExtractRotationQuat()
                measured.append(np.r_[list(xyz),quat.GetReal(),list(quat.GetImaginary())])
                if stride and (i%stride==0 or i==len(ref['q'])-1):capture(out/'frames'/f'frame_{i:05d}.png')
            steps.result(True, states=len(measured))
            steps.finish()
            measured=np.asarray(measured);quat=measured[:,3:]/np.linalg.norm(measured[:,3:],axis=1,keepdims=True)
            offset=offsets;cross=2*np.cross(quat[:,1:],offset);tip=measured[:,:3]+offset+quat[:,:1]*cross+np.cross(quat[:,1:],cross)
            # Compose the measured USD flange quaternion with the tool frame (wxyz).
            tcpquat=np.column_stack([quat[:,0]*local[0]-quat[:,1:]@local[1:],
                quat[:,:1]*local[1:]+local[0]*quat[:,1:]+np.cross(quat[:,1:],local[1:])])
            actual_tcp=np.c_[tip,tcpquat];pos=np.linalg.norm(tip-tcp[:,:3],axis=1)*1000;rot=angle(tcpquat,tcp[:,3:])
            fkpos=np.linalg.norm(measured[:,:3]-ref['poses'][:,:3],axis=1)*1000;fkrot=angle(quat,ref['poses'][:,3:])
            origpos=np.linalg.norm(tip-original_tcp[:,:3],axis=1)*1000
            origrot=angle(tcpquat,original_tcp[:,3:])
            gun_world=np.array(gun_world)
            np.savez_compressed(out/'measurements.npz',gun_world=gun_world,original_tcp=original_tcp,
                original_position_error_mm=origpos,original_rotation_error_deg=origrot,tool_offsets=offsets,q=ref['q'],reference=ref['poses'],actual=measured,reference_tcp=tcp,measured_tcp=actual_tcp,
                tcp_position_error_mm=pos,tcp_rotation_error_deg=rot,fk_position_error_mm=fkpos,fk_rotation_error_deg=fkrot)
            np.savetxt(out/'tcp_errors.csv',np.c_[np.arange(len(pos)),pos,rot],delimiter=',',header='sample,position_mm,rotation_deg',comments='')
            assert stage.Flatten().Export(str(out/'scene.usda'))
            report=dict(task=key,status='PASSED' if pos.max()<=.1 and rot.max()<=.1 else 'FAILED',reference_sha256=digest,source_sha256=source_sha,
                measurement_sha256=sha(out/'measurements.npz'),sample_count=len(pos),position_max_mm=float(pos.max()),rotation_max_deg=float(rot.max()),
                fk_position_max_mm=float(fkpos.max()),fk_rotation_max_deg=float(fkrot.max()),seconds=time.perf_counter()-started,
                commanded_q_only=True,independent_pose_measurement='USD world flange transform after articulation command and app.update',
                thresholds=dict(position_mm=.1,rotation_deg=.1),station_collision='INDEPENDENT_SOURCE_AND_LOD_AUDIT',
                dynamics='Gravity and drives disabled; no dynamic-control validation',industrial_success=False,
                gun_asset_sha256=sha(ROOT/"results/v55/isaac_gun.npz"),gun_triangles=len(F),
                original_position_max_mm=float(origpos.max()),original_rotation_max_deg=float(origrot.max()),
                original_pose_passed=bool(origpos.max()<=.1 and origrot.max()<=.1),
                geometry_scope='Visible original gun rigidly mounted, measured per state; FCL geometry audited separately')
            write(out/'validation.json',report);ledger.append(report);write(session/'ledger.json',ledger);done.add(key)
            passed=report["status"]=="PASSED"
            replay.result(passed, states=len(pos), position_mm=report["position_max_mm"],
                          rotation_deg=report["rotation_max_deg"])
            replay.finish()
            mark(key, phase, "isaac_completed", passed=passed, key=task.get("trace_key"),
                 sha256=digest, states=len(pos))
            flush()
            print('ISAAC RESULT',key,report['status'],len(pos),pos.max(),rot.max(),flush=True)
        if queue['complete'] and len(done)==len(queue['tasks']):break
        time.sleep(2)
    write(session/'completed.json',dict(status='COMPLETED',tasks=len(done),source_sha256=source_sha))
    mark(None, "batch", "isaac_session_completed", tasks=len(done))
except Exception:
    failed=True;(session/'error.txt').write_text(traceback.format_exc());traceback.print_exc()
finally:
    flush()
    write(session/'execution.json',dict(exit_code=1 if failed else 0,native_cleanup='SKIPPED_EXPLICIT_WORKAROUND',
        reason='Existing Isaac native teardown deadlock workaround; task outputs committed synchronously'))
    sys.stdout.flush();sys.stderr.flush();os._exit(1 if failed else 0)
