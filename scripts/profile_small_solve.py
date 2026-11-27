"""Compare exact small linear-system backends; synthetic SPD systems only."""
import time
import numpy as np
import torch
from industrial_cppflow.io import write_json
torch.manual_seed(421);rows=[]
for n in [128,1024,4096]:
    J=torch.randn(n,6,7,device='cuda');A=J.transpose(1,2)@J+.001*torch.eye(7,device='cuda');b=torch.randn(n,7,1,device='cuda')
    methods={
        'solve':lambda:torch.linalg.solve(A,b),
        'solve_ex':lambda:torch.linalg.solve_ex(A,b,check_errors=False)[0],
        'cholesky':lambda:torch.cholesky_solve(b,torch.linalg.cholesky_ex(A,check_errors=False)[0]),
        'inverse_ex':lambda:torch.linalg.inv_ex(A,check_errors=False)[0]@b,
        'numpy_cpu':lambda:torch.tensor(np.linalg.solve(A.cpu().numpy(),b.cpu().numpy()),device='cuda')}
    for name,fn in methods.items():
        torch.cuda.synchronize();started=time.perf_counter();x=fn();torch.cuda.synchronize()
        row=dict(batch=n,backend=name,seconds=time.perf_counter()-started,residual_max=float((A@x-b).abs().max()))
        rows.append(row);print(row,flush=True)
write_json('results/v3/small_solve_profile.json',dict(rows=rows,scope='shared GPU synthetic diagnostic, not final speed claim'))
