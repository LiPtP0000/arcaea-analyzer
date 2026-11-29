"""Refit the locked specification on 610, before opening 118 test labels."""
from common import *
lock=read(OUT/'FINAL_FROZEN.json');name=lock['selected'];folder=OUT/'evaluation'/name
previous=read(folder/'model.json')
child([OUT/'evaluate.py','worker',name,'--seed',-1,'--fold',-1],OUT/'logs/final-refit.log')
full=read(folder/'full.json.gz');model=full['model'];assert model['trainingRows']==model['preprocessing']['trainingCount']==610
assert set(full['trainingIds']).isdisjoint(read(OUT/'test-ids.json'))
write(folder/'model.json',model)
summary=read(folder/'summary.json');summary.update(fullAudit=full['audit'],benchmarkFull=full['benchmarks']);write(folder/'summary.json',summary)
write(OUT/'final-refit-audit.json',dict(selected=name,trainingRows=610,testRowsExcluded=118,lockedBeforeRefit=True,maxParameterDifferenceFromPrelockRefit=float(abs(np.array(model['parameters'])-previous['parameters']).max()),trainingIds=full['trainingIds']))
print('POST-LOCK FULL-610 REFIT PASS',flush=True)
