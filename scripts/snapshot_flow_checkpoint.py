"""Read an atomically replaced latest.pt into immutable evaluation artifacts."""
import argparse,pickle,os
from pathlib import Path
import torch
from industrial_cppflow.io import read_json,write_json,sha256

def main():
    p=argparse.ArgumentParser();p.add_argument('--checkpoint-root',required=True);p.add_argument('--output-root',required=True)
    a=p.parse_args();root=Path(a.checkpoint_root);state=torch.load(root/'latest.pt',map_location='cpu',weights_only=False)
    out=Path(a.output_root)/f'step{state["step"]:06d}'
    if out.exists():raise FileExistsError(out)
    out.mkdir(parents=True);m=read_json(root/'manifest.json')
    with (out/'best_weights.pkl').open('wb') as f:pickle.dump(state['model'],f)
    # Immutable generated data; hardlink avoids recomputation and copies. The
    # manifest explicitly distinguishes a latest-step snapshot from best NLL.
    os.link(root/'dataset.npz',out/'dataset.npz')
    write_json(out/'weights_manifest.json',dict(urdf_sha256=m['urdf_sha256'],network=m['network'],
        weights_sha256=sha256(out/'best_weights.pkl'),dataset_sha256=sha256(out/'dataset.npz'),
        steps=state['step'],selection='latest checkpoint at snapshot time, NOT validation-best',source_checkpoint=str(root),
        formal_eligible=False))
    write_json(out/'snapshot.json',{'step':state['step'],'training_elapsed_s':state['elapsed_s'],'scope':'immutable evaluation only'})
    print(out,flush=True)

if __name__=='__main__':main()
