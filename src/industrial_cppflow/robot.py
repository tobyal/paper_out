"""Single-source serial-chain model, with a strict formal-calibration gate."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from .geometry import matrix_pose
from .io import read_json,write_json,sha256


class CalibrationMissing(RuntimeError):
    pass


def require_verified(config, tool=None, wobj=None):
    missing=[]
    for key in ('kinematics','rail','collision_model'):
        if config.get(key,{}).get('status') not in ('VERIFIED','DOCUMENTED'):
            missing.append(key)
    for category,name in (('tools',tool),('wobjs',wobj)):
        if name is not None and config.get(category,{}).get(name,{}).get('status')!='VERIFIED':
            missing.append(category+'/'+name)
    if missing:raise CalibrationMissing('calibration_missing: '+', '.join(missing))


class SerialRobot:
    """Independent double-precision FK/Jacobian from the same URDF used by JRL/Isaac."""
    def __init__(self,urdf):
        self.urdf=Path(urdf)
        root=ET.parse(urdf).getroot();self.joints=[];self.names=[];self.types=[];self.limits=[]
        for j in root.findall('joint'):
            o=j.find('origin');a=j.find('axis');lim=j.find('limit')
            xyz=np.fromstring(o.get('xyz','0 0 0'),sep=' ')
            rpy=np.fromstring(o.get('rpy','0 0 0'),sep=' ')
            T=np.eye(4);T[:3,3]=xyz;T[:3,:3]=Rotation.from_euler('xyz',rpy).as_matrix()
            typ=j.get('type');axis=np.fromstring(a.get('xyz'),sep=' ') if a is not None else np.zeros(3)
            self.joints.append((j.get('name'),typ,T,axis,j.find('child').get('link')))
            if typ!='fixed':
                self.names.append(j.get('name'));self.types.append(typ)
                self.limits.append([float(lim.get('lower')),float(lim.get('upper'))])
        self.limits=np.array(self.limits);self.ndof=len(self.names)

    def transforms(self,q):
        if len(q)!=self.ndof:raise ValueError('wrong DOF count')
        T=np.eye(4);frames={'rail_base':T.copy()};i=0;origins=[];axes=[]
        for _,typ,origin,axis,child in self.joints:
            T=T@origin
            if typ!='fixed':
                origins.append(T[:3,3].copy());axes.append(T[:3,:3]@axis)
                motion=np.eye(4)
                if typ=='prismatic':motion[:3,3]=axis*q[i]
                else:motion[:3,:3]=Rotation.from_rotvec(axis*q[i]).as_matrix()
                T=T@motion;i+=1
            frames[child]=T.copy()
        return frames,np.asarray(origins),np.asarray(axes)

    def fk(self,qs,link='flange'):
        return np.array([matrix_pose(self.transforms(q)[0][link]) for q in np.atleast_2d(qs)])

    def jacobian(self,q,T_flange_tcp=None):
        frames,origins,axes=self.transforms(q)
        T=frames['flange'] if T_flange_tcp is None else frames['flange']@T_flange_tcp
        J=np.zeros((6,self.ndof))
        for i,typ in enumerate(self.types):
            if typ=='prismatic':J[:3,i]=axes[i]
            else:J[:3,i]=np.cross(axes[i],T[:3,3]-origins[i]);J[3:,i]=axes[i]
        return J


def build_robot(config_path,output_root,formal=True):
    cfg=read_json(config_path)
    if formal:require_verified(cfg)
    out=Path(output_root);out.mkdir(parents=True,exist_ok=True)
    robot=ET.Element('robot',name=cfg['name']);ET.SubElement(robot,'link',name='rail_base')
    for j in cfg['joints']:
        link=ET.SubElement(robot,'link',name=j['child'])
        if j.get('mesh'):
            vis=ET.SubElement(link,'visual');geom=ET.SubElement(vis,'geometry')
            mesh=(Path(config_path).resolve().parents[2]/j['mesh']).resolve()
            ET.SubElement(geom,'mesh',filename=str(mesh))
            collision=ET.SubElement(link,'collision');cg=ET.SubElement(collision,'geometry')
            ET.SubElement(cg,'mesh',filename=str(mesh))
        node=ET.SubElement(robot,'joint',name=j['name'],type=j['type'])
        ET.SubElement(node,'parent',link=j['parent']);ET.SubElement(node,'child',link=j['child'])
        ET.SubElement(node,'origin',xyz=' '.join(map(str,j['xyz'])),rpy=' '.join(map(str,j.get('rpy',[0,0,0]))))
        if j['type']!='fixed':
            ET.SubElement(node,'axis',xyz=' '.join(map(str,j['axis'])))
            # JRL requires a positive finite velocity even for FK-only use; this
            # parser placeholder is explicitly ASSUMED, never used for timing.
            ET.SubElement(node,'limit',lower=str(j['limits'][0]),upper=str(j['limits'][1]),effort='0',velocity=str(j.get('velocity_parser_placeholder',1.)))
            # No fabricated drive/dynamics: only kinematic state setting is supported.
    path=out/'robot.urdf';ET.indent(robot);ET.ElementTree(robot).write(path,encoding='utf-8',xml_declaration=True)
    write_json(out/'manifest.json',{'config':str(config_path),'config_sha256':sha256(config_path),
               'urdf_sha256':sha256(path),'formal_eligible':formal,'source_status':cfg['kinematics']['status'],
               'velocity_effort':'ASSUMED parser-only velocity=1, effort=0; no drive simulation, time parameterization or physical speed claims. JRL rejects zero and Klampt rejects inf.',
               'scope':cfg['scope']})
    return path


def jrl_robot(urdf,capsules=None):
    from jrl.robot import Robot
    independent=SerialRobot(urdf)
    robot=Robot(name='abb_irb4400_l10_rail',urdf_filepath=str(Path(urdf).resolve()),
                active_joints=independent.names,base_link='rail_base',end_effector_link_name='flange',
                ignored_collision_pairs=[],collision_capsules_by_link=capsules)
    robot.formal_robot_name='ABB IRB4400/L10 + rail (reconstructed debug)'
    # Upstream joint-FK folds the fixed flange into the last actuated frame.
    # A rotated terminal flange then rotates the last joint axis incorrectly
    # in JRL's stock Jacobian. Use full LINK FK to retain the true joint frames.
    from types import MethodType
    robot.upstream_jacobian=robot.jacobian
    robot.jacobian=MethodType(link_frame_jacobian,robot)
    return robot


def link_frame_jacobian(robot,x,out_device=None,dtype=None):
    import torch
    dtype=dtype or x.dtype;device=out_device or x.device
    frames=robot.forward_kinematics(x,return_full_link_fk=True,out_device=device,dtype=dtype)
    end=frames[:,-1,:3,3];J=torch.zeros((len(x),6,robot.ndof),device=device,dtype=dtype);i=0
    for link_index,joint in enumerate(robot._end_effector_kinematic_chain,1):
        if not joint.is_actuated:continue
        axis=torch.as_tensor(joint.axis_xyz,device=device,dtype=dtype)
        world_axis=frames[:,link_index,:3,:3]@axis
        if joint.joint_type=='prismatic':J[:,3:,i]=world_axis
        else:
            J[:,:3,i]=world_axis
            J[:,3:,i]=torch.cross(world_axis,end-frames[:,link_index,:3,3],dim=1)
        i+=1
    return J
