"""Intermediate high-mean penalties, declared after the coarse followup grid."""
import rebuild as r
from rebuild import *

REFINEMENT={
 'split-center02':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,splitBonus=True,highCenter=.2),
 'split-center035':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,splitBonus=True,highCenter=.35),
 'split-center05':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,splitBonus=True,highCenter=.5),
 'full-center035':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,highCenter=.35),
 'full-center05':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,highCenter=.5),
}
BOUNDARY={
 'split-center025':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,splitBonus=True,highCenter=.25),
 'split-center0275':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,splitBonus=True,highCenter=.275),
 'split-center03':dict(balance=.1,density=.1,tech=True,bonus=True,tail=True,splitBonus=True,highCenter=.3),
}

def register():
    from followup import register as earlier
    earlier();r.VARIANTS.update(REFINEMENT);r.VARIANTS.update(BOUNDARY)

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--boundary',action='store_true');args=parser.parse_args()
    rows,parent=setup()
    p=dict(stage='intermediate-high-center',reason='Coarse penalties0 and1 bracket the high-bias/MAE tradeoff; inspect intermediate0.2,0.35,0.5 with identical feature and density settings.',
           initialGrid='protocol.json',coarseGrid='followup-protocol.json',variants=REFINEMENT,
           developmentOnly=True,heldoutUsed=False,independentValidation=False)
    variants=REFINEMENT
    path=OUT/'refinement-protocol.json'
    if args.boundary:
        variants=BOUNDARY;path=OUT/'boundary-protocol.json'
        p=dict(stage='boundary-midpoints',reason='Split penalty0.2 passes MAE but misses high-bias and one bonus fold;0.35 meets high-bias and all-fold bonus but misses MAE. Inspect0.25,0.275,0.3, then stop this exploration.',
               precedingGrid='refinement-protocol.json',variants=BOUNDARY,developmentOnly=True,heldoutUsed=False,independentValidation=False)
    if path.exists():assert s.read(path)==p
    s.write(path,p);register()
    s.write(OUT/'refinement-process.json',dict(pid=os.getpid(),pgid=os.getpgrp(),started=time.time(),command=sys.argv))
    evaluate(rows,parent,s.read(OUT/'features.json'),list(variants))
if __name__=='__main__':main()
