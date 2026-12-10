"""Inspect trimmed distal surfaces in the private STEP, without exporting meshes."""
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepAdaptor import BRepAdaptor_Surface
from v5_common import ROOT,write,sha,read
def main():
    out=ROOT/'results/v52';e=read(out/'tool_evidence.json')
    p=next((ROOT/'data/raw/涂装工站').glob('*F2.stp'));assert sha(p)==e['tool_step_sha256']
    reader=STEPControl_Reader();reader.ReadFile(str(p));reader.TransferRoots()
    it=TopExp_Explorer(reader.OneShape(),TopAbs_FACE);rows=[];n=0
    while it.More():
        face=TopoDS.Face_s(it.Current());it.Next();b=Bnd_Box();BRepBndLib.AddOptimal_s(face,b,False,False)
        v=list(b.Get());s=BRepAdaptor_Surface(face);k=s.GetType().name
        if v[-1]>=e['step_bbox_optimal_mm'][-1]-30:
            axis=None
            if k in ['GeomAbs_Cylinder','GeomAbs_Cone','GeomAbs_Plane']:axis=list(getattr(s,k.split('_')[-1])().Axis().Direction().Coord())
            rows.append(dict(face=n,type=k,bbox=v,axis=axis))
        n+=1
    distal=[r for r in rows if abs(r['bbox'][-1]-e['step_bbox_optimal_mm'][-1])<.01]
    assert len(distal)==4 and all(r['type']=='GeomAbs_Sphere' for r in distal)
    write(out/'tool_step/trimmed_distal.json',dict(face_count=n,within_30_mm=rows,distal_faces=[r['face'] for r in distal],source_sha256=sha(p),script_sha256=sha(__file__)))
if __name__=='__main__':main()
