"""Cold-start one or more native V6.3 baselines under the nominal input projection."""
import argparse
import os
from pathlib import Path
import platform
import subprocess
import tempfile
import time

from v61_cold_validate import ROOT, RESULTS, code_digests, sandbox, stage_inputs, write
from v62_timing import clock


def run(args):
    out=(ROOT/args.output).resolve()
    if out.parent != RESULTS or not out.name.startswith("v63"):
        raise ValueError("Choose a fresh results/v63* output directory")
    agg=RESULTS/"aggregate"/out.name
    if out.exists() or agg.exists():
        raise FileExistsError("The output directory or aggregate already exists")
    out.mkdir()
    agg.mkdir()
    before=code_digests()
    workers=[]
    shell=None
    with tempfile.TemporaryDirectory(prefix=".v63-nominal-",dir=ROOT.parent) as tmp:
        tree=Path(tmp)/"results"
        approved=stage_inputs(tree,out,agg)
        shell=sandbox(tree,out,agg)
        subprocess.run([*shell,"bash","-ec",
            "test ! -e results/v62_clean_full/tasks && test ! -e results/v61_clean/tasks && "
            "test ! -e results/v5/initial && test -z \"$(ls -A deliveries)\""],check=True)
        t0,m0=clock()
        env=dict(os.environ,V62_TRACE=str(out/"timing"),V62_START_NS=str(t0),
                 V62_START_MONO_NS=str(m0),OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1",MKL_NUM_THREADS="1",
                 PYTHONPATH="src:scripts")
        write(out/"campaign.json",dict(start_epoch_ns=t0,start_monotonic_ns=m0,methods=args.methods,
            smoke=args.smoke,planning_only=args.planning_only,nominal_input_hashes=approved,
            host=platform.node(),cpu_count=len(os.sched_getaffinity(0)),
            os=platform.platform(),gpu=subprocess.check_output(
            ["nvidia-smi","--query-gpu=index,name,memory.used,utilization.gpu","--format=csv"],text=True),
            code_sha256=before))
        def launch(label, command):
            with (out/(label+".log")).open("wb") as log:
                return subprocess.Popen([*shell,*command],env=env,stdout=log,stderr=subprocess.STDOUT)
        geo=["envs/geometry/bin/python","-u"]
        prep=[*geo,"scripts/v63_assets.py","--output",str(out)]
        if args.smoke:
            prep.append("--smoke")
        rc=launch("prepare",prep).wait()
        if rc:
            raise RuntimeError("Nominal model conversion failed; see prepare.log")
        from v5_common import read
        cfg=read(out/"input.json")["settings"]
        methods={}
        for method in args.methods:
            folder=out/method
            folder.mkdir()
            epoch,mono=clock()
            write(folder/"start.json",dict(epoch_ns=epoch,monotonic_ns=mono))
            if method=="B1":
                gpu=cfg["B1"]["gpu_ids"]
                count=2 if args.smoke else len(gpu)
                for shard in range(count):
                    cmd=["env",f"CUDA_VISIBLE_DEVICES={gpu[shard]}","envs/planning/bin/python","-u",
                         "scripts/v63_cppflow.py","--output",str(out),"--shard",str(shard),"--shards",str(count)]
                    workers.append(launch(f"{method}_planner_{shard}",cmd))
            else:
                count=2 if args.smoke else cfg["Tesseract"]["worker_counts"][method]
                runtime=ROOT/"envs/v63_noble/rootfs"
                for shard in range(count):
                    cmd=["bwrap","--die-with-parent","--unshare-user","--uid","0","--gid","0",
                         "--ro-bind",str(runtime),"/","--dev","/dev","--proc","/proc",
                         "--ro-bind",str(ROOT),str(ROOT),"--bind",str(out),str(out),
                         "--chdir",str(ROOT),"/opt/tesseract/bin/python","-u","scripts/v63_tesseract.py",
                         "--output",str(out),"--method",method,"--shard",str(shard),"--shards",str(count)]
                    workers.append(launch(f"{method}_planner_{shard}",cmd))
            methods[method]=(count,workers[-count:])
        while methods:
            for method,(count,jobs) in list(methods.items()):
                if all(p.poll() is not None for p in jobs):
                    epoch,mono=clock()
                    codes=[p.returncode for p in jobs]
                    write(out/method/"planning_end.json",dict(epoch_ns=epoch,monotonic_ns=mono,
                                                               exit_codes=codes,workers=count))
                    print(method,"worker exit",codes,flush=True)
                    del methods[method]
            if methods:
                time.sleep(.25)
        if not args.planning_only:
            rc=launch("verification",[*geo,"scripts/v63_verify.py","--output",str(out)]).wait()
            if rc:
                raise RuntimeError("Independent verification failed; see verification.log")
        epoch,mono=clock()
    write(out/"campaign_end.json", dict(epoch_ns=epoch,monotonic_ns=mono,
                                      code_unchanged=before==code_digests()))
    return out


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--output",required=True)
    p.add_argument("--methods",nargs="+",choices=("B1","B2","B3"),required=True)
    p.add_argument("--smoke",action="store_true")
    p.add_argument("--planning-only",action="store_true")
    a=p.parse_args()
    if len(set(a.methods))!=len(a.methods):
        p.error("Each method may be run once per output directory")
    run(a)


if __name__=="__main__":
    main()
