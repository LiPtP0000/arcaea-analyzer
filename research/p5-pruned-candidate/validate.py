"""Serial verification with dedicated process groups and retained logs."""
from pathlib import Path
import subprocess,os,time,json,sys
ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'runs/p5-pruned-candidate';PY=ROOT/'src/arcaea/app/python.sh'
stages=[('physical',[str(PY),'research/p5-pruned-candidate/test_physical.py']),('research-formulas',['node','--single-threaded','research/p5-pruned-candidate/verify_formulas.mjs']),('npm-test',['npm','test']),('npm-research',['npm','run','test:research']),('npm-formulas',['npm','run','check:formulas'])]
state=json.loads((OUT/'verification.json').read_text()) if (OUT/'verification.json').exists() else dict(checks={})
for name,cmd in stages:
    if len(sys.argv)>1 and name not in sys.argv[1:]:continue
    with (OUT/(name+'.log')).open('w') as log:
        proc=subprocess.Popen(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        state['checks'][name]=dict(command=cmd,pid=proc.pid,pgid=os.getpgid(proc.pid),started=time.time())
        (OUT/'verification.json').write_text(json.dumps(state,indent=2));print('START',name,proc.pid,flush=True)
        code=proc.wait();state['checks'][name].update(exitCode=code,finished=time.time());state['passed']=len(state['checks'])==len(stages) and all(q.get('exitCode')==0 for q in state['checks'].values())
        (OUT/'verification.json').write_text(json.dumps(state,indent=2));print('END',name,code,flush=True)
        if code:sys.exit(code)
