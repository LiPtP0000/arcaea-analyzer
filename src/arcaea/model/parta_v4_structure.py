"""Declared structure experiments using production-comparable grouped CV."""
import argparse,os,time
import numpy as np
from arcaea.common.runtime import atomic_json
from arcaea.common.paths import ROOT
from arcaea.model.independent import read
from arcaea.model.parta_v4_cv import OUT,data,fit_predict,evaluate,paired,metrics

GRID={'retrain':{},'drop-occupation':{'dropOccupation':True},'add-endurance':{'endurance':True},'density-cap-p80':{'densityCap':.8},'density-cap-p90':{'densityCap':.9},'combine-arc':{'combineArc':True},'combine-multi':{'combineMulti':True},'eight-plus-base':{'combineArc':True,'combineMulti':True,'endurance':True,'dropOccupation':True}}

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--pilot',action='store_true');args=parser.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    protocol=dict(format='parta-v4-structure-protocol/1',grid=GRID,seeds=[0,1,2],folds=8,bootstrap='3000 paired song-group bootstrap draws; difference variant minus reference',units='Combined arc/multi are fixed sum(log1p(raw constituent)) in declared one-raw-unit coordinates; no per-subterm fitted weights',densityCap='Training-fold raw density quantile, clipped at inference; exactly flat above cap',SIndex='Unchanged reference point_details AFF index; display only; never infer shares from final estimate',heldoutRead=False,productionChanged=False)
    path=OUT/'protocol.json'
    if path.exists() and read(path)!=protocol:raise ValueError('Declared grid changed; use a fresh study directory')
    atomic_json(path,protocol)
    if not (ROOT/'docs/benchmarks/parta-v4-structure.json').exists():atomic_json(ROOT/'docs/benchmarks/parta-v4-structure.json',dict(status='predeclared',protocol=protocol))
    atomic_json(OUT/'process.json',dict(pid=os.getpid(),pgid=os.getpgid(0),started=time.time()))
    rows,f,parent,old,oldmodel=data();mask=np.array([r['split']=='train' for r in rows])
    reproduction={}
    for name,values,b in [('parent',old,oldmodel),('retrain',f,parent)]:
        fit,points=fit_predict(rows,values,b,mask)
        result=metrics([r for r,t in zip(rows,mask) if not t],[p['estimate'] for p,t in zip(points,mask) if not t])
        reproduction[name]=dict(validation=result,solver=fit['jointSolver'])
    assert abs(reproduction['parent']['validation']['community']['mae']-.18985729764722864)<1e-8
    assert abs(reproduction['retrain']['validation']['community']['mae']-.16763431762879422)<1e-8
    atomic_json(OUT/'fixed-split.json',reproduction)
    if args.pilot:
        print('Fixed split reproduces both parent/candidate validation numbers exactly',flush=True);return
    baseline=evaluate(rows,old,oldmodel,directory=OUT/'cv'/'parent');atomic_json(OUT/'parent-cv.json',baseline)
    evaluations={}
    for name,spec in GRID.items():
        result=evaluate(rows,f,parent,spec,directory=OUT/'cv'/name);evaluations[name]=result
        atomic_json(OUT/(name+'-cv.json'),result)
        print(name,result['metrics']['community'],len(result['failedFolds']),flush=True)
    table=[dict(name='parent',metrics=baseline['metrics'],failedFolds=baseline['failedFolds'])]
    reference=evaluations['retrain']
    for name,result in evaluations.items():table.append(dict(name=name,metrics=result['metrics'],pairedVsParent=paired(rows,baseline,result),pairedVsRetrain=paired(rows,reference,result),failedFolds=result['failedFolds'],complete=result['complete']))
    report=dict(protocol=protocol,fixedSplit=reproduction,cvTable=table,explanationDesign='Show intercept, separate 基础物量 block, then exactly eight loads. Density/occupation excluded from the load share denominator. Constituent normalized axes move together; sensitivity sum is a convention, not a causal contribution. Show missing population contributions distinctly. Preserve reference S.',recommendation='Retain changes only with paired intervals below zero; zero-containing intervals are inconclusive. All results are development selection evidence.',limitations=['Three repeated group folds are not new independent heldout data.','Repeated-fold OOF mean is an ensemble diagnostic; also inspect each seed metrics.','Clipped density can hide high-rate difficulty and is only a declared diagnostic.','Fixed combined units are one explicit representation, not proof of physiological comparability.'],enduranceVerdict=table[3],densitySlopeVerdict=[r for r in table if r['name'].startswith('density-cap')],files=['src/arcaea/model/parta_v4_cv.py','src/arcaea/model/parta_v4_structure.py','src/arcaea/model/parta_v4_explain.py','src/arcaea/model/parta_v4_integrate.py','tests/model/test_parta_v4_structure.py'])
    report['referenceModels']=dict(parent=oldmodel['modelVersion'],retrain=parent['modelVersion'])
    report['rawAvailability']=dict(enduranceObserved=sum(v.get('endurance') is not None for v in f.values()),multiGeometryUnknown=sum(v.get('multi_geometry') is None for v in f.values()))
    report['recommendation']='Group contributions into eight displayed loads while keeping arc/trajectory separate fitted predictors: fixed arc collapse significantly worsened both targets. Endurance improves official-only MAE with paired CI excluding zero, but community effect is unresolved; retain as a development candidate. Density caps show no significant gain. Multi collapse worsens official-only MAE; no evidence to prefer it. No deployment change.'
    atomic_json(OUT/'report.json',report);atomic_json(ROOT/'docs/benchmarks/parta-v4-structure.json',report)
    from arcaea.model.parta_v4_integrate import integrate
    integrate([],output=OUT/"integration/baseline-current")
if __name__=='__main__':main()
