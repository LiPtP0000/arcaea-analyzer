"""Serial stage driver with recorded process groups and bounded logs."""
from common import *
import subprocess, signal

def main():
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('--from-stage');parser.add_argument('--reuse-npm-test',action='store_true');args=parser.parse_args()
    process('reproduce');rows,_=setup();guard()
    py=str(ROOT/'src/arcaea/app/python.sh')
    stages=[('phase0',[py,'research/p6-systematic/forensic.py'])]
    stages += [(action,[py,'research/p6-systematic/run.py',action]) for action in ['A','nested','supplement','nested-density','physical','BC','D']]
    stages += [('fit-audit',[py,'research/p6-systematic/audit_models.py']),('report',[py,'research/p6-systematic/p6_report.py']),('physical-tests',[py,'research/p6-systematic/test_p6.py']),
      ('p6-formulas',['node','--single-threaded','research/p6-systematic/verify_formulas.mjs']),('npm-test',['npm','test']),
      ('npm-research',['npm','run','test:research']),('npm-formulas',['npm','run','check:formulas'])]
    state=s.read(OUT/'verification.json') if args.from_stage else dict(checks={},passed=False)
    if args.from_stage:
        names=[name for name,_ in stages];start=names.index(args.from_stage)
        assert all(state['checks'].get(n,{}).get('exitCode')==0 for n in names[:start]),'Earlier stages are incomplete'
        stages=stages[start:];state['passed']=False
    for name,command in stages:
        if name=='npm-test' and args.reuse_npm_test:
            assert state['checks'].get(name,{}).get('exitCode')==0,'npm test has not passed'
            print('REUSE',name,'completed separately after unchanged product inputs',flush=True);continue
        guard()
        with (OUT/(name+'.log')).open('w') as log:
            proc=subprocess.Popen(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            state['checks'][name]=dict(command=command,pid=proc.pid,pgid=os.getpgid(proc.pid),started=time.time());write('verification.json',state)
            print('START',name,proc.pid,flush=True)
            try:
                while True:
                    try:code=proc.wait(timeout=30);break
                    except subprocess.TimeoutExpired:
                        guard()
                        if log.tell()>16*1024**2:raise RuntimeError('Stage log exceeds16MiB; stop task group')
            except BaseException:
                os.killpg(proc.pid,signal.SIGTERM)
                try:proc.wait(timeout=10)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
                state['checks'][name].update(interrupted=True,finished=time.time());write('verification.json',state);raise
            state['checks'][name].update(exitCode=code,finished=time.time());write('verification.json',state);print('END',name,code,flush=True)
            if code:sys.exit(code)
    state['passed']=all(q.get('exitCode')==0 for q in state['checks'].values());write('verification.json',state)
    # Refresh final check evidence without repeating the paired bootstrap.
    from p6_report import refresh_validation
    refresh_validation()

if __name__=='__main__':main()
