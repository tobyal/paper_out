"""Import the shared URDF and measure independent simulator flange poses.

This experiment uses the explicitly reconstructed model. It does NOT validate
industrial calibration, tool TCPs, or industrial collisions.
"""
import argparse,json,traceback
from pathlib import Path
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--reference',required=True)
p.add_argument('--output-root',required=True);p.add_argument('--station-usd')
p.add_argument('--capture-stride',type=int,default=0)
p.add_argument('--batch-exit',action='store_true',help='After awaited captures and synchronous artifact writes, exit this process without Kit cleanup (known native teardown deadlock workaround)')
args,_=p.parse_known_args()
out=Path(args.output_root).resolve();out.mkdir(parents=True,exist_ok=True)
if (out/'validation.json').exists():raise FileExistsError('Simulation run exists; use a new output directory')
import hashlib
source_snapshot=Path(__file__).read_bytes();(out/'implementation.py').write_bytes(source_snapshot)
source_hash=hashlib.sha256(source_snapshot).hexdigest()
# This headless importer/renderer shares an installation cache. Serialize our
# own runs before starting Kit; concurrent instances can stall import/shutdown.
import fcntl
simulation_lock=(Path(__file__).resolve().parents[1]/'results'/'.isaac_replay.lock').open('w')
fcntl.flock(simulation_lock,fcntl.LOCK_EX)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':1280,'height':720,'active_gpu':0,'physics_gpu':0,'multi_gpu':False})
execution_failed=False
try:
    import omni.kit.app,omni.usd,omni.timeline
    from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema,Gf,UsdLux,PhysicsSchemaTools,Sdf
    manager=omni.kit.app.get_app().get_extension_manager()
    manager.set_extension_enabled_immediate('omni.scene.optimizer.core',True)
    manager.set_extension_enabled_immediate('isaacsim.robot.schema',True)
    from isaacsim.asset.importer.urdf.impl import URDFImporter,URDFImporterConfig
    cfg=URDFImporterConfig(urdf_path=str(Path(args.urdf).resolve()),usd_path=str(out/'imported'),
        merge_fixed_joints=False,fix_base=True,collision_from_visuals=False,
        allow_self_collision=False,joint_target_type='none')
    usd_path=URDFImporter(cfg).import_urdf()
    if not usd_path:raise RuntimeError('URDF import returned no asset')
    context=omni.usd.get_context();context.open_stage(usd_path)
    for _ in range(20):app.update()
    stage=context.get_stage();UsdGeom.SetStageMetersPerUnit(stage,1.);UsdGeom.SetStageUpAxis(stage,'Z')
    physics=UsdPhysics.Scene.Define(stage,'/PhysicsScene');physics.CreateGravityMagnitudeAttr(0.)
    roots=[]
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):roots.append(str(prim.GetPath()))
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)
    if len(roots)!=1:raise RuntimeError(f'Expected one articulation, got {roots}')
    # Empty rail_base has no visual/inertial tag and is omitted as a rigid body
    # by this importer. It must remain a body between world fixed joint and rail.
    rail_prim=stage.GetPrimAtPath(roots[0])
    UsdPhysics.RigidBodyAPI.Apply(rail_prim)
    PhysxSchema.PhysxRigidBodyAPI.Apply(rail_prim).CreateDisableGravityAttr(True)
    # The importer also redirects the empty root to the asset root and anchors
    # robot_base, silently eliminating the rail DOF. Restore URDF connectivity.
    rail_path=rail_prim.GetPath()
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.Joint) and prim.GetName()=='external_axis':
            UsdPhysics.Joint(prim).GetBody0Rel().SetTargets([rail_path])
        if prim.IsA(UsdPhysics.FixedJoint) and prim.GetName()=='fix_base_joint':
            UsdPhysics.Joint(prim).GetBody1Rel().SetTargets([rail_path])
    # The empty rail root is now an actual articulated link. Export every
    # intermediate scene to make importer/physics failures inspectable.
    stage.Flatten().Export(str(out/'scene_before_physics.usda'))
    from isaacsim.core.experimental.prims import Articulation
    # Importer puts joint prims in a Physics sibling of Geometry. Wrap the asset
    # ancestor, otherwise USD discovery under rail_base misses those joints.
    robot=Articulation(str(stage.GetDefaultPrim().GetPath()))
    flange_prims=[prim for prim in stage.Traverse() if prim.GetName()=='flange']
    if len(flange_prims)!=1:raise RuntimeError(f'flange lookup failed: {len(flange_prims)}')
    import carb
    carb.settings.get_settings().set('/physics/updateToUsd',True)
    omni.timeline.get_timeline_interface().play()
    for _ in range(10):app.update()
    print('DISCOVERED_DOFS',robot.dof_names,flush=True)
    ref=np.load(args.reference);names=ref['joint_names'].tolist();indices=[robot.dof_names.index(x) for x in names]
    if args.station_usd:
        if 'T_C_B0' not in ref:raise ValueError('Station view requires explicit nominal base transform')
        station=UsdGeom.Xform.Define(stage,'/StationNominal')
        station.GetPrim().GetReferences().AddReference(str(Path(args.station_usd).resolve()))
        # Converted station vertices are already metres. Keep robot in B0 and
        # place the CAD frame using the same inverse base transform as planning.
        station.AddTransformOp().Set(Gf.Matrix4d(np.linalg.inv(ref['T_C_B0']).T.tolist()))
    light=UsdLux.DomeLight.Define(stage,'/Light');light.CreateIntensityAttr(1500)
    camera=UsdGeom.Camera.Define(stage,'/Camera');camera.CreateFocalLengthAttr(22)
    camera.CreateHorizontalApertureAttr(36);camera.CreateVerticalApertureAttr(20.25)
    look=Gf.Matrix4d();look.SetLookAt(Gf.Vec3d(6,-8,4.4),Gf.Vec3d(1,-1,0.4),Gf.Vec3d(0,0,1))
    camera.AddTransformOp().Set(look.GetInverse())
    if 'target' in ref:
        curve=UsdGeom.BasisCurves.Define(stage,'/NominalTarget')
        display_target=ref['nominal_tcp_target'] if 'nominal_tcp_target' in ref else ref['target']
        curve.CreateTypeAttr('linear');curve.CreateCurveVertexCountsAttr([len(display_target)])
        curve.CreatePointsAttr([Gf.Vec3f(*map(float,p[:3])) for p in display_target])
        curve.CreateWidthsAttr([.004]);curve.SetWidthsInterpolation('constant');curve.CreateDisplayColorAttr([Gf.Vec3f(0,1,1)])
    if 'T_F_TCP' in ref and np.linalg.norm(ref['T_F_TCP'][:3,3])>0:
        indicator=UsdGeom.BasisCurves.Define(stage,str(flange_prims[0].GetPath())+'/NominalOffsetIndicator')
        indicator.CreateTypeAttr('linear');indicator.CreateCurveVertexCountsAttr([2])
        indicator.CreatePointsAttr([Gf.Vec3f(0,0,0),Gf.Vec3f(*map(float,ref['T_F_TCP'][:3,3]))])
        indicator.CreateWidthsAttr([.008]);indicator.SetWidthsInterpolation('constant')
        indicator.CreateDisplayColorAttr([Gf.Vec3f(1,.4,0)])
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    viewport=get_active_viewport();viewport.camera_path='/Camera'
    def capture_complete(filename):
        import asyncio,time
        capture=capture_viewport_to_file(viewport,str(filename))
        pending=asyncio.ensure_future(capture.wait_for_result())
        deadline=time.monotonic()+30
        while not pending.done():
            if time.monotonic()>deadline:raise TimeoutError('Viewport capture did not finish: '+str(filename))
            app.update()
        pending.result()
    for _ in range(20):app.update()
    if args.capture_stride:(out/'frames').mkdir(exist_ok=True)
    print('DOF_NAMES',robot.dof_names,'MAP',indices,flush=True)
    # Actual PhysX scene-query interface. Mesh query uses convex approximation,
    # so these debug overlaps are not a detailed-mesh clearance certificate.
    from omni.physx import get_physx_scene_query_interface
    import xml.etree.ElementTree as ET
    adjacent={tuple(sorted((j.find('parent').get('link'),j.find('child').get('link')))) for j in ET.parse(args.urdf).getroot().findall('joint')}
    def body_name(prim):
        while prim and not prim.IsPseudoRoot():
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):return prim.GetName()
            prim=prim.GetParent()
        return None
    query_meshes=[prim for prim in Usd.PrimRange.Stage(stage,Usd.TraverseInstanceProxies())
                  if prim.IsA(UsdGeom.Mesh) and prim.HasAPI(UsdPhysics.CollisionAPI)]
    collision_rows=[];measured=[]
    for row,q in enumerate(ref['q']):
        robot.set_dof_positions(q[None],dof_indices=indices)
        robot.set_dof_velocities(np.zeros((1,len(q))),dof_indices=indices)
        app.update()
        matrix=UsdGeom.XformCache().GetLocalToWorldTransform(flange_prims[0])
        xyz=matrix.ExtractTranslation();quat=matrix.ExtractRotationQuat()
        measured.append(np.r_[list(xyz),quat.GetReal(),list(quat.GetImaginary())])
        pairs=set()
        for mesh in query_meshes:
            origin_body=body_name(mesh)
            def on_hit(hit):
                other=body_name(stage.GetPrimAtPath(str(hit.collision)))
                if origin_body and other and origin_body!=other:
                    pair=tuple(sorted((origin_body,other)))
                    if pair not in adjacent:pairs.add(pair)
                return True
            encoded=PhysicsSchemaTools.encodeSdfPath(mesh.GetPath())
            get_physx_scene_query_interface().overlap_mesh(encoded[0],encoded[1],on_hit,False)
        collision_rows.append({'sample_id':row,'nonadjacent_pairs':[list(p) for p in sorted(pairs)]})
        if args.capture_stride and (row%args.capture_stride==0 or row==len(ref['q'])-1):
            capture_complete(out/'frames'/f'frame_{row:05d}.png')
    measured=np.asarray(measured)
    pos=np.linalg.norm(measured[:,:3]-ref['poses'][:,:3],axis=1)*1000
    a=measured[:,3:]/np.linalg.norm(measured[:,3:],axis=1,keepdims=True)
    b=ref['poses'][:,3:]/np.linalg.norm(ref['poses'][:,3:],axis=1,keepdims=True)
    b=b*np.where((a*b).sum(axis=1)<0,-1,1)[:,None]
    rot=np.rad2deg(4*np.arctan2(np.linalg.norm(a-b,axis=1),np.linalg.norm(a+b,axis=1)))
    np.savetxt(out/'simulated_flange_path.csv',np.c_[np.arange(len(measured)),measured],delimiter=',',
               header='sample_id,x_m,y_m,z_m,qw,qx,qy,qz',comments='')
    np.savez_compressed(out/'measurements.npz',q=ref['q'],reference=ref['poses'],actual=measured,pos_err_mm=pos,rot_err_deg=rot)
    robot.set_dof_positions((ref['q'][-1] if 'target' in ref else np.zeros(len(names)))[None],dof_indices=indices);app.update()
    try:
        from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
        viewport=get_active_viewport();viewport.camera_path='/Camera'
        for _ in range(10):app.update()
        capture_complete(out/'robot_zero.png')
    except Exception as e:print('SCREENSHOT_UNAVAILABLE',repr(e),flush=True)
    stage.Flatten().Export(str(out/'scene.usda'))
    report={'status':'PASSED' if pos.max()<.05 and rot.max()<.05 else 'FAILED',
        'status_meaning':'FK agreement only; see separate target pose and collision fields',
        'source_sha256':source_hash,
        'shutdown_mode':'direct batch process exit after artifact commit' if args.batch_exit else 'native Kit cleanup',
        'scope':str(ref['scope']) if 'scope' in ref else 'synthetic_debug',
        'task_id':str(ref['task_id']) if 'task_id' in ref else None,
        'station_visual':args.station_usd,'station_collision':'NOT_ENABLED',
        'sample_count':len(measured),'max_position_mm':float(pos.max()),'max_rotation_deg':float(rot.max()),
        'dof_names':robot.dof_names,'requested_joint_mapping':indices,'articulation_root':roots[0],
        'industrial_success':False,'verified_industrial_eligible':False,
        'tool_tcp_status':'FLANGE_PROXY' if 'T_F_TCP' in ref and np.allclose(ref['T_F_TCP'],np.eye(4)) else 'UNVERIFIED',
        'collision_validated':False,'collision_validation':'DEBUG_CONVEX_OVERLAP_ONLY' if query_meshes else 'NO_QUERY_MESHES',
        'query_mesh_count':len(query_meshes),'convex_overlap_states':sum(bool(r['nonadjacent_pairs']) for r in collision_rows),
        'dynamics':'gravity and drives disabled; default imported inertial estimates are not physical measurements'}
    if 'target' in ref:
        target=ref['target'];b=target[:,3:]/np.linalg.norm(target[:,3:],axis=1,keepdims=True)
        b=b*np.where((a*b).sum(axis=1)<0,-1,1)[:,None]
        rerr=np.rad2deg(4*np.arctan2(np.linalg.norm(a-b,axis=1),np.linalg.norm(a+b,axis=1)))
        perr=np.linalg.norm(measured[:,:3]-target[:,:3],axis=1)*1000
        report.update(target_position_max_mm=float(perr.max()),target_rotation_max_deg=float(rerr.max()),
            dense_target_pose_status='PASSED' if perr.max()<=.1 and rerr.max()<=.1 else 'FAILED')
    if 'nominal_tcp_target' in ref and 'T_F_TCP' in ref:
        tool=ref['T_F_TCP']
        if not np.allclose(tool[:3,:3],np.eye(3)):raise ValueError('Simulator TCP measurement currently supports translation-only nominal tools')
        # Rotate the nominal offset by each independently measured flange quaternion.
        offset=np.broadcast_to(tool[:3,3],(len(a),3));cross=2*np.cross(a[:,1:],offset)
        tip=measured[:,:3]+offset+a[:,:1]*cross+np.cross(a[:,1:],cross)
        tip_error=np.linalg.norm(tip-ref['nominal_tcp_target'][:,:3],axis=1)*1000
        report.update(nominal_tcp_position_max_mm=float(tip_error.max()),nominal_tcp_rotation_max_deg=float(rerr.max()),
            nominal_tcp_pose_status='PASSED' if tip_error.max()<=.1 and rerr.max()<=.1 else 'FAILED',
            nominal_tool_offset_m=tool[:3,3].tolist())
    (out/'collision_report.json').write_text(json.dumps({'query':'PhysX overlap_mesh (convex query shape)',
        'minimum_clearance':None,'geometry_status':'imported main-chain meshes, convex approximation; missing tool/rail/auxiliary linkage',
        'query_meshes':[str(p.GetPath()) for p in query_meshes],'samples':collision_rows,'industrial_success':False},indent=2))
    (out/'validation.json').write_text(json.dumps(report,indent=2));print('ISAAC_KINEMATICS_RESULT',report,flush=True)
except Exception:
    execution_failed=True
    err=traceback.format_exc();(out/'error.txt').write_text(err)
    (out/'validation.json').write_text(json.dumps({'status':'FAILED','error':err},indent=2));raise
finally:
    if args.batch_exit:
        # All measurements, USD exports and image capture futures have completed.
        # Native Kit shutdown intermittently deadlocks in app.shutdown even
        # sequentially. Preserve that diagnosis; release this batch process's
        # resources through the OS without claiming native teardown succeeded.
        import os,sys
        (out/'execution.json').write_text(json.dumps({'artifacts_committed':not execution_failed,
            'native_cleanup':'SKIPPED_EXPLICIT_WORKAROUND','reason':'Isaac 6.0.1 native teardown deadlock; prior watchdog traces preserved',
            'exit_code':1 if execution_failed else 0},indent=2))
        sys.stdout.flush();sys.stderr.flush();os._exit(1 if execution_failed else 0)
    app.close(wait_for_replicator=False)
