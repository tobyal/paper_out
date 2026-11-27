"""Read-only STEP assembly extraction using OpenCASCADE, no guessed joints."""
import argparse,json,collections
from pathlib import Path
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence,TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.gp import gp_Trsf
from industrial_cppflow.io import sha256,write_json

p=argparse.ArgumentParser();p.add_argument('--step',required=True);p.add_argument('--output-root',required=True)
args=p.parse_args();out=Path(args.output_root);out.mkdir(parents=True,exist_ok=True)
doc=TDocStd_Document(TCollection_ExtendedString('audit'))
reader=STEPCAFControl_Reader();reader.SetNameMode(True)
status=reader.ReadFile(args.step)
if int(status)!=1:raise RuntimeError(f'STEP read status {status}')
if not reader.Transfer(doc):raise RuntimeError('STEP transfer failed')
st=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main());roots=TDF_LabelSequence();st.GetFreeShapes(roots)
parts=[]

def name(label):
    a=TDataStd_Name()
    return a.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(),a) else 'unnamed'

def walk(label,placement,ancestry):
    loc=placement*st.GetLocation_s(label)
    actual=label
    if st.IsReference_s(label):
        actual=TDF_Label();st.GetReferredShape_s(label,actual)
    nm=name(actual);seq=TDF_LabelSequence()
    if st.GetComponents_s(actual,seq) and seq.Length():
        for i in range(1,seq.Length()+1):walk(seq.Value(i),loc,ancestry+[nm])
        return
    shape=st.GetShape_s(actual).Moved(loc)
    box=Bnd_Box();BRepBndLib.Add_s(shape,box)
    ex=TopExp_Explorer(shape,TopAbs_FACE);cylinders=[];faces=0
    while ex.More():
        face=TopoDS.Face_s(ex.Current());surface=BRepAdaptor_Surface(face);faces+=1
        if surface.GetType()==GeomAbs_Cylinder:
            c=surface.Cylinder();axis=c.Axis();point=axis.Location();direction=axis.Direction()
            prop=GProp_GProps();BRepGProp.SurfaceProperties_s(face,prop)
            cylinders.append({'point_mm':[point.X(),point.Y(),point.Z()],
                              'direction':[direction.X(),direction.Y(),direction.Z()],
                              'radius_mm':c.Radius(),'surface_area_mm2':prop.Mass()})
        ex.Next()
    cylinders.sort(key=lambda x:-x['surface_area_mm2'])
    item={'name':nm,'ancestry':ancestry,'bbox_raw_mm':list(box.Get()),'face_count':faces,
          'cylinders':cylinders,'placement':[[loc.Transformation().Value(i,j) for j in range(1,5)] for i in range(1,4)]}
    parts.append(item);print(nm,'bounds',item['bbox_raw_mm'],'cylinders',len(cylinders),flush=True)
    # Main-chain visual meshes only; auxiliary linkage kinematics remain unresolved.
    offsets={'BASE':(0,0,0),'LINK01':(0,0,0),'LINK02':(.2,0,.68),
             'LINK03':(.2,0,1.57),'LINK04':(.2,0,1.72),
             'LINK05':(1.7,0,1.72),'LINK06':(1.7,0,1.72)}
    for label,origin in offsets.items():
        if nm.endswith('_'+label+'_CAD'):
            xf=gp_Trsf();xf.SetValues(.001,0,0,-origin[0],0,.001,0,-origin[1],0,0,.001,-origin[2])
            local=BRepBuilderAPI_Transform(shape,xf,True).Shape()
            BRepMesh_IncrementalMesh(local,.001,False,.3,True).Perform()
            writer=StlAPI_Writer();writer.ASCIIMode=False
            dest=out/(label.lower()+'.stl');writer.Write(local,str(dest))
            item['visual_mesh']=dest.name;item['link_origin_in_cad_m']=origin
            item['mesh_sha256']=sha256(dest)

for i in range(1,roots.Length()+1):walk(roots.Value(i),TopLoc_Location(),[])
write_json(out/'step_assembly.json',{'source':args.step,'source_sha256':sha256(args.step),
           'status':'PASSED','scope':'geometric assembly/cylinder extraction, not calibrated robot model',
           'parts':parts,'kinematic_definition_status':'MISSING'})
