"""Convert only nominal industrial inputs to baseline planner model formats."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

from v5_common import ROOT, load, read, sha, write
from paper_collision_common import robot_meshes
from v6_common import Target, URDF, WEIGHTS
from v62_timing import Span, journaled


GUN = ROOT/"results/v55/isaac_gun.npz"
VEHICLE = ROOT/"results/v42/geometry"
LINKS = ["robot_base", *(f"link_{i}" for i in range(1, 7))]
JOINTS = ["external_axis", *(f"joint_{i}" for i in range(1, 7))]
SMOKE = ("R11_W005", "R11_W020", "R12_W008", "R21_W003", "R22_W019", "R22_W020")


def write_xml(path, x):
    ET.indent(x, space="  ")
    ET.ElementTree(x).write(path, encoding="utf-8", xml_declaration=True)


def mesh_collision(link, path):
    g=ET.SubElement(ET.SubElement(link,"collision"),"geometry")
    ET.SubElement(g,"mesh",filename=path.as_posix())


def numbers(x):
    return " ".join(format(float(v), ".17g") for v in x)


def add_joint(urdf, parent, child, transform):
    j=ET.SubElement(urdf,"joint",name=child+"_fixed",type="fixed")
    ET.SubElement(j,"parent",link=parent)
    ET.SubElement(j,"child",link=child)
    ET.SubElement(j,"origin",xyz=numbers(transform[:3,3]),
                  rpy=numbers(Rotation.from_matrix(transform[:3,:3]).as_euler("xyz")))


def capsule(points):
    points=np.unique(points,axis=0)
    center=points.mean(axis=0)
    axis=np.linalg.svd(points-center,full_matrices=False)[2][0]
    relative=points-center
    p=relative@axis
    radial2=np.sum((relative-p[:,None]*axis)**2,axis=1)
    radius=np.sqrt(radial2.max())+1e-7
    slack=np.sqrt(np.maximum(0,radius**2-radial2))
    lo=np.min(p+slack)
    hi=np.max(p-slack)
    if hi<lo:
        lo=hi=(lo+hi)/2
    return np.r_[center+lo*axis,center+hi*axis,radius].tolist()


def boxes(vertices, triangles, pitch):
    """AABBs of CAD triangles grouped by centroid in a fixed metric grid."""
    grouped=vertices[triangles]
    cells=np.floor(grouped.mean(1)/pitch).astype(int)
    _, indices=np.unique(cells, axis=0, return_inverse=True)
    lower=np.full((indices.max()+1,3), np.inf)
    upper=np.full_like(lower,-np.inf)
    np.minimum.at(lower,indices,grouped.min(1))
    np.maximum.at(upper,indices,grouped.max(1))
    return np.c_[lower,upper]


def srdf(path, robot_name, kin, contact, pairs):
    s=ET.Element("robot",name=robot_name,version="1.0.0")
    group=ET.SubElement(s,"group",name="rail_arm")
    ET.SubElement(group,"chain",base_link="rail_base",tip_link="tcp")
    ET.SubElement(s,"kinematics_plugin_config",filename=kin.as_posix())
    ET.SubElement(s,"contact_managers_plugin_config",filename=contact.as_posix())
    for a,b in pairs:
        ET.SubElement(s,"disable_collisions",link1=a,link2=b,reason="Adjacent")
    write_xml(path,s)


def kinematics(path, solution, resolution):
    # Factory names and keys follow the official Tesseract kinematics documentation.
    # YAML is emitted as JSON to avoid an additional dependency on the planning host.
    forward=dict(base_link="rail_base",tip_link="tcp")
    arm=dict(base_link="robot_base",tip_link="tcp")
    config=dict(manipulator_reach=3.0,
                positioner_sample_resolution=[dict(name="external_axis",value=resolution)],
                positioner=dict(class_="KDLFwdKinChainFactory",
                                config=dict(base_link="rail_base",tip_link="robot_base")),
                manipulator=dict(class_="KDLInvKinChainLMAFactory",config=arm))
    for obj in (config["positioner"],config["manipulator"]):
        obj["class"]=obj.pop("class_")
    inverse_kind="ROPInvKin" if solution=="rop" else "KDLInvKinChainLMA"
    data={"kinematic_plugins": {
        "search_libraries":["tesseract_kinematics_kdl_factories","tesseract_kinematics_rop_factories"],
        "fwd_kin_plugins":{"rail_arm":{"default":"KDLFwdKinChain","plugins":{
            "KDLFwdKinChain":{"class":"KDLFwdKinChainFactory","config":forward}}}},
        "inv_kin_plugins":{"rail_arm":{"default":inverse_kind,"plugins":{
            inverse_kind:{"class":inverse_kind+"Factory","config":config if solution=="rop" else forward}}}},
    }}
    write(path,data)


@journaled
def prepare(out, config, smoke=False):
    model=out/"models"
    model.mkdir()
    with Span(None,"batch","model_conversion") as timer:
        nominal=read(ROOT/"results/v53/uniform/design.json")
        tools={}
        for name in ("0","45","75"):
            frame=np.array(nominal["configurations"]["common_"+name])
            frame[:3,3]+=(180-nominal["chosen"]["offset_mm"])*.001*frame[:3,2]
            tools[name]=frame.tolist()
        source=[{k:r[k] for k in ("task","target","target_sha256")}
                for r in read(ROOT/"results/v5/manifest.json")["tasks"]]
        assert len(source)==162 and len({x["task"] for x in source})==162
        rows=sorted((r for r in source if not smoke or r["task"] in SMOKE),key=lambda r:r["task"])
        gun=load(GUN)
        gun_positions=gun["vertices_m"]@gun["registration"][:3,:3].T+gun["registration"][:3,3]
        gun_file=model/"gun_flange.stl"
        trimesh.Trimesh(gun_positions,gun["triangles"],process=False).export(gun_file)
        meshes,_=robot_meshes()
        caps={"rail_base":None}
        for link in LINKS:
            mesh=meshes[link]
            vertices=mesh["vertices"]@mesh["origin"][:3,:3].T+mesh["origin"][:3,3]
            caps[link]=capsule(vertices)
        caps["flange"]=capsule(gun_positions)
        write(model/"capsules.json",caps)
        proxy_boxes=[]
        car_meshes={}
        for name in ("frame","lower","doors"):
            lod=load(VEHICLE/(name+".npz"))
            proxy_boxes.extend(boxes(lod["vertices"],lod["indices"],config["B1"]["box_pitch_m"]).tolist())
            path=model/(name+".ply")
            trimesh.Trimesh(lod["vertices"],lod["indices"],process=False).export(path)
            car_meshes[name]=path
        np.save(model/"obstacle_boxes.npy",np.asarray(proxy_boxes))
        contact=model/"contact_managers.yaml"
        write(contact,{"contact_manager_plugins":{
            "search_libraries":["tesseract_collision_fcl_factories","tesseract_collision_bullet_factories"],
            "discrete_plugins":{"default":"FCLDiscreteBVHManager","plugins":{
                "FCLDiscreteBVHManager":{"class":"FCLDiscreteBVHManagerFactory"}}},
            "continuous_plugins":{"default":"BulletCastBVHManager","plugins":{
                "BulletCastBVHManager":{"class":"BulletCastBVHManagerFactory"}}}}})
        base_urdf=ET.parse(URDF).getroot()
        mesh_collision(base_urdf.find("./link[@name='flange']"),gun_file)
        write_xml(model/"cppflow.urdf",base_urdf)
        stage_groups={}
        for r in rows:
            t=Target(r,tools)
            r.update(nodes=t.n,tool=t.tool_id,robot=t.task.split("_")[0])
            dest=model/(r["robot"]+"_"+r["tool"])
            r["model"]=dest.relative_to(ROOT).as_posix()
            transform=np.linalg.inv(t.base)
            r["nominal_targets"]=str((model/(t.task+"_targets.npz")).relative_to(ROOT))
            np.savez_compressed(ROOT/r["nominal_targets"], tcp=t.tcp, flange=t.flange,
                                rail=t.rail,frame=t.base,reference_rail=t.data["external_axis_m"])
            if dest in stage_groups:
                base,rail=stage_groups[dest]
                assert np.array_equal(base,t.base) and np.array_equal(rail,t.rail)
                continue
            stage_groups[dest]=(t.base,t.rail)
            dest.mkdir()
            tree=ET.parse(model/"cppflow.urdf").getroot()
            tree.set("tesseract:make_convex","false")
            limit=tree.find("./joint[@name='external_axis']/limit")
            limit.attrib.update(lower=str(t.rail[0]),upper=str(t.rail[1]))
            for j in tree.findall("joint"):
                lim=j.find("limit")
                if lim is not None:
                    lim.attrib["effort"]="1.0"  # URDF bookkeeping; no dynamics.
            for key,path in car_meshes.items():
                name="vehicle_"+key
                mesh_collision(ET.SubElement(tree,"link",name=name),path)
                add_joint(tree,"rail_base",name,transform)
            ET.SubElement(tree,"link",name="tcp")
            add_joint(tree,"flange","tcp",t.tool)
            write_xml(dest/"robot.urdf",tree)
            pairs=list(zip(["rail_base",*LINKS], [*LINKS,"flange"]))
            pairs.extend((x,y) for i,x in enumerate(car_meshes) for y in list(car_meshes)[i+1:])
            pairs=[("vehicle_"+a,"vehicle_"+b) if a in car_meshes else (a,b) for a,b in pairs]
            for kind in ("rop","chain"):
                kin=dest/("kinematics_"+kind+".yaml")
                kinematics(kin,kind,config["Tesseract"]["rail_resolution_m"])
                srdf(dest/("robot_"+kind+".srdf"),tree.attrib["name"],kin,contact,pairs)
        if not smoke:
            assert sum(r["nodes"] for r in rows)==5796
        data=dict(tasks=rows,tools=tools,settings=config,scope="industrial_nominal",
                  weights_sha256=sha(WEIGHTS/"best_weights.pkl"),robot_sha256=sha(URDF),
                  gun_sha256=sha(GUN),boxes=len(proxy_boxes),
                  vehicle_lod_hashes={k:sha(VEHICLE/(k+".npz")) for k in car_meshes})
        write(out/"input.json",data)
        timer.result(True,paths=len(rows),nodes=sum(r["nodes"] for r in rows),cuboids=len(proxy_boxes))
    return data


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--smoke",action="store_true")
    args=p.parse_args()
    prepare(args.output.resolve(),read(ROOT/"configs/v63_experiment.json"),args.smoke)
