from common import *
for name in ('Original-P8D','Ref-P8D-clean','Base-P10'):
    child([OUT/'evaluate.py','run',name],OUT/f'logs/{name}.log')
    print('COMPLETE',name,flush=True)

from paired_bootstrap import bootstrap
names=('Original-P8D','Ref-P8D-clean','Base-P10');records={n:read(OUT/f'evaluation/{n}/summary.json') for n in names}
b=bootstrap(read(OUT/'phase0_baseline/rows.json'),{n:r['pred'] for n,r in records.items()},[('Ref-P8D-clean','Original-P8D'),('Base-P10','Original-P8D'),('Base-P10','Ref-P8D-clean')]);b['OOF']='610 family OOF; ordinary Designant and Lament Rain inputs; original 118 excluded from all fits'
write(OUT/'baseline-bootstrap.json',b)
