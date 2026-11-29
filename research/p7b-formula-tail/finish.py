"""Complete best-analytic objectives, audit and report, serially."""
from engine import *
def main():
 write(OUT/'process-finish.json',dict(pid=os.getpid(),pgid=os.getpgrp(),started=time.time(),command=sys.argv))
 for name,spec in SPECS.items():
  if 'F2b' in name and name!='F2b' and not (OUT/(name+'.json')).exists():evaluate(name,spec)
 def stage(script,log):
  guard()
  with (OUT/log).open('w') as fp:
   proc=subprocess.run([sys.executable,'-s','-B',str(Path(__file__).with_name(script))],stdout=fp,stderr=subprocess.STDOUT)
  if proc.returncode:raise RuntimeError(f'{script} failed {proc.returncode}: {log}')
 stage('report.py','report-single.log');stage('combine.py','combine.log');stage('audit.py','audit.log')
 verification=dict(checks={'independentAudit':s.read(OUT/'audit.json')['passed']},notRun={'npm test':'ctest and model tests write build/current/Testing or runtime outside P7B authorized write boundary','npm run test:research':'existing research suites contain non-P7B output paths; isolated P7B audit used instead'},scope='No source, active model, package, UI or P6 data writes',passed=s.read(OUT/'audit.json')['passed'])
 write(OUT/'verification.json',verification);stage('report.py','report-final.log');stage('supplement.py','supplement.log')
if __name__=='__main__':main()
