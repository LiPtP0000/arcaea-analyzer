"""Replay one exported chart without the repository, labels or an artifact DB.

Usage: python replay.py charts/0001 --output RECHECKED.json
"""
import argparse,gzip,json,os,resource,signal,subprocess,tempfile
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('chart',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--timeout',type=int,default=60);a=p.parse_args()
    root=Path(__file__).resolve().parent;folder=(root/a.chart).resolve()
    with gzip.open(folder/'ExecutionPlan.json.gz','rb') as stream:body=stream.read(128*1024**2+1)
    if len(body)>128*1024**2:raise ValueError('Execution plan exceeds 128MiB bound')
    with tempfile.TemporaryDirectory(prefix='b-replay-') as tmp:
        plan=Path(tmp)/'plan.json';plan.write_bytes(body)
        def limits():
            resource.setrlimit(resource.RLIMIT_CORE,(0,0));resource.setrlimit(resource.RLIMIT_FSIZE,(128*1024**2,128*1024**2));resource.setrlimit(resource.RLIMIT_AS,(3*1024**3,3*1024**3))
        env=dict(os.environ,ARCAEA_RULES_DIR=str(root/'rules'),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1')
        with a.output.open('xb') as output:
            child=subprocess.Popen([str(root/'analyzer-engine'),'check',str(folder/'chart.aff'),str(plan)],stdout=output,env=env,start_new_session=True,preexec_fn=limits)
            try:code=child.wait(timeout=a.timeout)
            except BaseException:
                os.killpg(child.pid,signal.SIGTERM)
                try:child.wait(timeout=3)
                except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
                raise
        raise SystemExit(code)


if __name__=='__main__':main()
