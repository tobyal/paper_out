"""V6 fixed tool and common experiment bookkeeping."""
import csv

import numpy as np
from v5_common import ROOT, load, population, read, sha, write

from industrial_cppflow.geometry import angular_distance, tool_poses

OUT = ROOT / "results/v6"
PUBLIC = ROOT / "results/aggregate/v6"
URDF = ROOT / "assets/assumption_robot/robot.urdf"
WEIGHTS = ROOT / "checkpoints/abb_v2_capacity12_100k_seed0"
V54 = ROOT / "results/v54"
V55 = ROOT / "results/v55"
SEED = 1
BUDGETS = (1.,2.5,5.,10.,50.)
DAMPING = .001
K = 175
MESH_K = 64
CLEARANCE = .020
SCALE = np.r_[.020,np.repeat(np.deg2rad(7.),6)]


def table(path,rows):
    assert rows
    path.parent.mkdir(parents=True,exist_ok=True)
    fields=list(dict.fromkeys(k for r in rows for k in r))
    with path.open("w",encoding="utf-8",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=fields,lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def specification():
    nominal=read(ROOT/"results/v53/uniform/design.json")
    tools={}
    for name in ("0","45","75"):
        T=np.array(nominal["configurations"]["common_"+name])
        T[:3,3]+=(180-nominal["chosen"]["offset_mm"])*.001*T[:3,2]
        tools[name]=T.tolist()
    f=OUT/"specification.json"
    config=dict(seed=SEED,k=K,mesh_k=MESH_K,damping=DAMPING,budgets_s=BUDGETS,
                work_distance_mm=180,tools=tools,position_mm=.1,rotation_deg=.1,prismatic_step_mm=20,
                revolute_step_deg=7,environment_mm=20,
                gun_sha256=sha(V54/"isaac_gun.npz"),urdf_sha256=sha(URDF),
                weights_sha256=sha(WEIGHTS/"best_weights.pkl"),
                operating_scope="same-source RAPID industrial nominal simulation")
    if f.exists():
        import json
        assert read(f)==json.loads(json.dumps(config))
    else:
        write(f,config)
    return config


class Target:
    def __init__(self,row,tools):
        self.row=row;self.task=row["task"]
        path=ROOT/row["target"]
        assert sha(path)==row["target_sha256"]
        self.data=load(path)
        m=read(ROOT/"data/processed/tasks"/self.task/"metadata.json")
        self.tool_id=m["tool"].split("_")[1]
        self.tool=np.array(tools[self.tool_id])
        self.tcp=tool_poses(self.data["target"],self.data["T_F_TCP"])
        self.flange=tool_poses(self.tcp,np.linalg.inv(self.tool))
        self.rail=self.data["rail_limits_m"]
        self.base=self.data["T_C_B0"]
        self.n=len(self.tcp)

    def configure(self,robot):
        robot._actuated_joint_limits=list(robot.actuated_joints_limits)
        robot._actuated_joint_limits[0]=tuple(self.rail)
        return np.array(robot.actuated_joints_limits)

    def pose_eligible(self,q,robot,limits):
        q=np.asarray(q)
        finite=np.isfinite(q).all(-1)
        assert finite.any()
        a=tool_poses(robot.forward_kinematics_klampt(q[finite]),self.tool)
        ref=np.broadcast_to(self.tcp,(*q.shape[:-1],7))[finite]
        pos=np.linalg.norm(a[:,:3]-ref[:,:3],axis=1)*1000
        ang=np.rad2deg(angular_distance(a[:,3:],ref[:,3:]))
        good=finite.copy()
        good[finite]=(pos<=.1)&(ang<=.1)
        return good & ((q>=limits[:,0])&(q<=limits[:,1])).all(-1)

    def command(self,q,poses):
        return dict(q=q,poses=poses,nominal_tcp_target=self.tcp,T_F_TCP=self.tool,
                    T_C_B0=self.base,T_C_O=self.data["T_C_O"],source_target_sha256=self.row["target_sha256"])


def task_population():
    rows=sorted(population(),key=lambda row:row["task"])
    assert len(rows)==162 and len({r["task"] for r in rows})==162
    return rows
