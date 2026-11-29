"""Strict single-track admission precedes any composition."""
from engine import *
def main():
 aa=s.read(OUT/'admission.json');mm=s.read(OUT/'metrics.json')['metrics'];eligible={track:[n for n,a in aa.items() if a['accepted'] and n.startswith(track)] for track in ('F','M','T')}
 wins={t:min(nn,key=lambda n:mm[n]['communityRMSE']['value']) for t,nn in eligible.items() if nn};plans={}
 # F3-B2 is a calibration control, not analytic formula admission.
 if wins.get('F')=='F3-B2':del wins['F']
 for selected in (('F','M'),('F','T'),('F','M','T'),('M','T')):
  if not all(t in wins for t in selected):continue
  spec=copy.deepcopy(SPECS[wins[selected[0]]]);name='S-'+'+'.join(wins[t] for t in selected)
  for t in selected[1:]:
   add=SPECS[wins[t]]
   for k in ('multi','lds','q','capped','tail'):
    if k in add:spec[k]=add[k]
  if selected==('M','T'):spec['family']='pwl'
  plans[name]=spec;SPECS[name]=spec
 write(OUT/'combination-protocol.json',dict(singleTrackWinners=wins,eligible=eligible,plans=plans,reason='Only admitted single tracks combined; empty plans mean no qualified cross-track pair.'))
 for name,spec in plans.items():
  if not (OUT/(name+'.json')).exists():evaluate(name,spec)
if __name__=='__main__':main()
