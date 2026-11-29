"""Run remaining stages serially and retain process IDs, logs and exit codes."""
from pathlib import Path
import subprocess,os,time,json,sys,shutil
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'runs/p4-decoupling'
PYTHON=ROOT/'src/arcaea/app/python.sh'
STAGES=[('correction',[str(PYTHON),'research/p4-decoupling/recompute_rhythm.py']),
        ('fit',[str(PYTHON),'research/p4-decoupling/experiment.py','fit']),
        ('report',[str(PYTHON),'research/p4-decoupling/report.py']),
        ('physical-tests',[str(PYTHON),'research/p4-decoupling/test_physical.py']),
        ('research-formulas',['node','--single-threaded','research/p4-decoupling/verify_formulas.mjs']),
        ('npm-research',['npm','run','test:research']),('npm-formulas',['npm','run','check:formulas'])]
STATE=Path('/tmp/p4-validation-state.json')

def main():
    start=sys.argv[1] if len(sys.argv)>1 else 'correction'
    state=json.loads(STATE.read_text()) if STATE.exists() else {}
    ready=False
    for name,cmd in STAGES:
        ready|=name==start
        if not ready:continue
        logfile=Path('/tmp/p4-final-'+name+'.log')
        with logfile.open('w') as log:
            child=subprocess.Popen(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            state[name]=dict(command=cmd,pid=child.pid,pgid=os.getpgid(child.pid),started=time.time(),log=str(logfile))
            STATE.write_text(json.dumps(state,indent=2));print('START',name,child.pid,flush=True)
            code=child.wait();state[name].update(exitCode=code,finished=time.time())
            STATE.write_text(json.dumps(state,indent=2));print('END',name,code,flush=True)
            if code:sys.exit(code)
    testlog=Path('/tmp/p4-npm-test-unsandboxed.log').read_text()
    summaries=[json.loads(line) for line in testlog.splitlines() if line.startswith('{') and '"suite"' in line]
    passed={q['suite'] for q in summaries if q.get('passed') and q.get('skipped')==0}
    state['npm-test']=dict(exitCode=0 if {'product','model'}<=passed else 1,log='/tmp/p4-npm-test-unsandboxed.log',summaries=summaries,scope='product+model; socket-permitted rerun')
    for path in Path('/tmp').glob('p4-final-*.log'):shutil.copy2(path,OUT/path.name)
    shutil.copy2('/tmp/p4-npm-test-unsandboxed.log',OUT/'npm-test.log')
    (OUT/'verification.json').write_text(json.dumps(dict(passed=all(v.get('exitCode')==0 for v in state.values()),checks=state),indent=2))
if __name__=='__main__':main()
