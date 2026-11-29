"""Declared second-stage exploration after the first grid; never hidden tuning."""
import rebuild as r
from rebuild import *

FOLLOWUP={
 'split-bonus':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,splitBonus=True),
 'split-center1':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,splitBonus=True,highCenter=1.),
 'split-center4':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,splitBonus=True,highCenter=4.),
 'full-center1':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,highCenter=1.),
 'full-center4':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,highCenter=4.),
 'split-no-tail':dict(balance=.1,density=.1,tech=True,bonus=True,tail=False,splitBonus=True),
}

def register():r.VARIANTS.update(FOLLOWUP)

def main():
    rows,parent=setup()
    p=dict(stage='followup',reason='Initial max-merged bonus suppressed in most folds; distinguish instant and dynamic components. High-band training mean centering ablated explicitly.',
           initialGrid='protocol.json',variants=FOLLOWUP,preprocessing='For split bonus: separate training positive-p90 component scales and training all-row q95 raw gates; nonnegative log1p excess above gate, no inference label',
           developmentOnly=True,heldoutUsed=False,independentValidation=False)
    path=OUT/'followup-protocol.json'
    if path.exists():assert s.read(path)==p
    s.write(path,p);register()
    s.write(OUT/'followup-process.json',dict(pid=os.getpid(),pgid=os.getpgrp(),started=time.time(),command=sys.argv))
    evaluate(rows,parent,s.read(OUT/'features.json'),list(FOLLOWUP))
if __name__=='__main__':main()
