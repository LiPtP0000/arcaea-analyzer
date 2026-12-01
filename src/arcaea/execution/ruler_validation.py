"""Read-only motion-meter and handed-refinement checks on fixed audit inputs."""
import argparse
from collections import Counter, defaultdict
import copy
from decimal import Decimal
import gzip
import json
import math
from pathlib import Path
import re
from arcaea.app.pipeline import native
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json
from arcaea.execution.corpus_runner import add_parallel_arguments, run_charts, clamp_threads, atomic_gzip

ANCHORS=('abstrusedilemma:future','acheron:future','farawaylight:future','stasis:future','arghena:future')


def mirrored_aff(text):
    def arc(m):
        args=m.group(1).split(',')
        for i in (2,3):args[i]=str(Decimal(1)-Decimal(args[i].strip()))
        color=Decimal(args[7].strip())
        if color in (0,1):args[7]=str(1-color)
        return 'arc('+','.join(args)+')'
    def hold(m):
        args=m.group(1).split(',');args[2]=str(Decimal(5)-Decimal(args[2].strip()));return 'hold('+','.join(args)+')'
    text=re.sub(r'\barc\(([^)]*)\)',arc,text);text=re.sub(r'\bhold\(([^)]*)\)',hold,text)
    return re.sub(r'(?<![\w])\((-?\d+)\s*,\s*(-?\d+)\)',lambda m:f'({m.group(1)},{5-int(m.group(2))})',text)


def object_key(o,flip=False):
    g=dict(o.get('geometry') or {});x=o['point'][0]
    if flip:
        x=1-x
        if g:
            g['x0'],g['x1']=1-g['x0'],1-g['x1']
            if g['color'] in (0,1):g['color']=1-g['color']
    return (o['kind'],o['timeMs'],o['endMs'],o['group'],o['scorePerJudgment'],o['auxiliary'],o['width'],round(x,9),round(o['point'][1],9),tuple((k,round(v,9) if isinstance(v,(int,float)) else v) for k,v in sorted(g.items())))


def source_mapping(a,b):
    pool=defaultdict(list)
    for o in b['objects']:pool[object_key(o)].append(o['id'])
    return {o['id']:pool[object_key(o,True)].pop(0) for o in a['objects']}


def mirror_plan(p,mapping,grid=False):
    result=copy.deepcopy(p)
    for c in result['contacts']:
        c['finger']=('R' if c['finger'][0]=='L' else 'L')+c['finger'][1:]
        c['path']=[dict(k,point=[(1000000000-round(k['point'][0]*1e9))/1e9 if grid else 1-k['point'][0],*k['point'][1:]]) for k in c['path']]
        c['sources']=[mapping.get(x,x) for x in c.get('sources',[])]
        if c.get('pressSource') is not None:c['pressSource']=mapping[c['pressSource']]
        c.pop('judgmentHits',None)
    return result


def bare(p):
    result=dict(format=p['format'],contacts=copy.deepcopy(p['contacts']))
    for c in result['contacts']:c.pop('judgmentHits',None)
    return result


def subdivide(p):
    result=copy.deepcopy(p)
    for c in result['contacts']:
        path=[]
        for a,b in zip(c['path'],c['path'][1:]):
            for j in range(4):
                r=j/4;path.append(dict(timeMs=a['timeMs']+r*(b['timeMs']-a['timeMs']),point=[x+r*(y-x) for x,y in zip(a['point'],b['point'])]))
        path.append(c['path'][-1]);c['path']=path
    return result


def signature(p):
    r=p['report'];m=p['executionQualityMeasurements']['motionReview']
    events=p['executionQualityMeasurements']['arcHandActualEvents'];event_kinds=Counter()
    for key,count in events['ledger'].items():event_kinds[json.loads(key)[3]]+=count
    return dict(status=r['status'],coverage=r['coverage'],issues=dict(Counter((x['rule'],x.get('subtype','')) for x in r['issues'])),ambiguities=len(r['timelineAudit']['ambiguities']),ambiguityKinds=dict(Counter(x['kind'] for x in r['timelineAudit']['ambiguities'])),judgments=len(r['judgmentHits']),wrongHandEvents=events['count'],wrongHandEventKinds=dict(event_kinds),yellowLineClear=m['yellowLineClear'],yellowRegions=m['yellowRegionCount'],yellowKinds=dict(Counter(x['kind'] for x in m['yellowEvents'])),peakSpeed=m['route']['peakSpeed'],motionDemand=m['route']['motionDemand'])


def compare_signatures(a,b):
    categorical=('status','coverage','issues','ambiguities','ambiguityKinds','judgments','wrongHandEvents','wrongHandEventKinds','yellowLineClear','yellowRegions','yellowKinds')
    differences={k:[a[k],b[k]] for k in categorical if a[k]!=b[k]}
    for k in ('peakSpeed','motionDemand'):
        if a[k] is None or b[k] is None:
            if a[k]!=b[k]:differences[k]=[a[k],b[k]]
        elif abs(a[k]-b[k])>1e-7*max(1,abs(a[k])):differences[k]=[a[k],b[k]]
    return differences


def paths(p):return sorted((c['id'],c['finger'],c['startMs'],c['endMs'],c['path']) for c in p['contacts'])


def path_difference(expected,actual):
    a,b=paths(expected),paths(actual);result=dict(exact=a==b,maximumPointDrift=0.,maximumTimeDriftMs=0.,sameKnotTopology=True,allWithinRoundoff=True,firstDifference=None)
    if len(a)!=len(b):return dict(result,sameKnotTopology=False,withinMachineRoundoff=False,firstDifference='contact count')
    for x,y in zip(a,b):
        if x[:4]!=y[:4]:result['sameKnotTopology']=False;result['firstDifference']=result['firstDifference'] or [x[:4],y[:4]]
        if len(x[4])!=len(y[4]):result['sameKnotTopology']=False;result['firstDifference']=result['firstDifference'] or dict(contact=x[0],knotCounts=[len(x[4]),len(y[4])]);continue
        for i,(u,v) in enumerate(zip(x[4],y[4])):
            dt=abs(u['timeMs']-v['timeMs']);dp=max(abs(j-k) for j,k in zip(u['point'],v['point']));result['maximumTimeDriftMs']=max(result['maximumTimeDriftMs'],dt);result['maximumPointDrift']=max(result['maximumPointDrift'],dp)
            if dt>8*math.ulp(max(1.,abs(u['timeMs']),abs(v['timeMs']))) or any(abs(j-k)>8*math.ulp(max(1.,abs(j),abs(k))) for j,k in zip(u['point'],v['point'])):result['allWithinRoundoff']=False
            if u!=v and result['firstDifference'] is None:result['firstDifference']=dict(contact=x[0],knot=i,expected=u,actual=v)
    result['withinMachineRoundoff']=result['sameKnotTopology'] and result['allWithinRoundoff'];result['roundoffRule']='8 ULP at arithmetic magnitude including the reflection constant1; no game or motion threshold is changed'
    return result


def segmentation_case(item,out,*,lookup,threads_per_job=1):
    clamp_threads(threads_per_job)
    cid,label,path=item['payload']
    work=out/'processes'/item['id'].replace(':','--');work.mkdir(parents=True,exist_ok=True)
    raw=json.load(gzip.open(path,'rt'));original=bare(raw);aff=lookup[cid]['path'];a=native('check',aff,plan=original,timeout=60,work=work);b=native('check',aff,plan=subdivide(original),timeout=60,work=work);sa,sb=signature(a),signature(b);diff=compare_signatures(sa,sb)
    def serial(s):s=dict(s);s['issues']={f'{k[0]}:{k[1]}':v for k,v in s['issues'].items()};return s
    return (dict(chart=cid,input=label,evidenceUse='Meter reanalysis only; not a generation fallback',original=serial(sa),subdivided=serial(sb),segmentationInvariant=not diff,differences=str(diff)))

def mirror_case(item,out,*,lookup,strength,evidence_name,threads_per_job=1):
    clamp_threads(threads_per_job)
    cid=item['id'];work=out/'processes'/cid.replace(':','--');work.mkdir(parents=True,exist_ok=True)
    slug=cid.replace(':','--');aff=Path(lookup[cid]['path']);mpath=work/(slug+'.mirror.aff');mpath.write_text(mirrored_aff(aff.read_text()))
    a_source=json.load(gzip.open(out/'run/judgment'/(slug+'.json.gz'),'rt'));b_source=native('judgment',mpath,timeout=60,work=work);mapping=source_mapping(a_source,b_source)
    original=bare(json.load(gzip.open(out/'run/stages'/(slug+'.before-refine.json.gz'),'rt')));mirrored=mirror_plan(original,mapping,False)
    checked_a=native('check',aff,plan=original,timeout=60,work=work);checked_b=native('check',mpath,plan=mirror_plan(original,mapping,False),timeout=60,work=work);all_diff=compare_signatures(signature(checked_a),signature(checked_b));meter_diff={k:v for k,v in all_diff.items() if k in ('yellowLineClear','yellowRegions','yellowKinds','peakSpeed','motionDemand')};red_diff={k:v for k,v in all_diff.items() if k not in meter_diff}
    original['refinementOptions']=dict(strength=strength);mirrored['refinementOptions']=dict(strength=strength);a=native('refine',aff,plan=original,timeout=60,work=work);b=native('refine',mpath,plan=mirrored,timeout=60,work=work);ta,tb=a['trajectoryRefinement'],b['trajectoryRefinement'];difference=path_difference(mirror_plan(bare(a),mapping,False),bare(b));decisions=all(ta.get(k)==tb.get(k) for k in ('status','completed','searchCompleted','redLineClear','yellowLineClear','appliedTransactions','nominalProposals','replayChecks'));same=difference['withinMachineRoundoff'] and decisions;both=ta['completed'] and tb['completed'];searched=ta.get('searchCompleted',ta['completed']) and tb.get('searchCompleted',tb['completed'])
    saved=out/'validation-returned-plans';saved.mkdir(exist_ok=True)
    for side,value in [('original',a),('mirror',b)]:
        atomic_gzip(saved/(evidence_name+'--'+slug+'--'+side+'.json.gz'),value)
    return (dict(chart=cid,pathDifferences=difference,meterSymmetric=not meter_diff,meterDifferences=str(meter_diff),redDiagnosticDifferences=str(red_diff),redDecisionSymmetric=(not checked_a['report']['issues'] and not checked_a['report']['timelineAudit']['ambiguities'])==(not checked_b['report']['issues'] and not checked_b['report']['timelineAudit']['ambiguities']),redPrerequisitePassed=checked_a['report']['status']=='valid' and not checked_a['report']['timelineAudit']['ambiguities'],refinementExercised=ta['nominalProposals']>0 or tb['nominalProposals']>0,acceptedTransactionsExercisedBoth=ta['appliedTransactions']>0 and tb['appliedTransactions']>0,returnedCheckpointSymmetric=same,refinementDecisionsSymmetric=decisions,bitExactMirror=difference['exact'],bothCompleted=both,bothSearchesCompleted=searched,strictCompletedMirrorPassed=bool(searched and same),statuses=[ta['status'],tb['status']],transactions=[ta['appliedTransactions'],tb['appliedTransactions']],replayChecks=[ta['replayChecks'],tb['replayChecks']]))

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--out',type=Path,required=True);parser.add_argument('--evidence-name',default='ruler-and-mirror-validation');parser.add_argument('--extra-chart',action='append',default=[]);parser.add_argument('--strength',choices=('small','normal','deep'),default='small');add_parallel_arguments(parser);args=parser.parse_args();out=args.out;manifest=json.loads((out/'manifest.json').read_text());lookup={x['id']:x for x in manifest};cases=[];mirrors=[]
    inputs=[('abstrusedilemma:future','round20',ROOT/'runs/react-728/round-20/repaired/plans/abstrusedilemma--future.json.gz'),('abstrusedilemma:future','round23',ROOT/'runs/react-728/round-23/repaired/plans/abstrusedilemma--future.json.gz'),('farawaylight:future','fresh-survey',out/'run/plans/farawaylight--future.json.gz')]
    cases=[row for _,row in run_charts([dict(id=f'{cid}--{label}',payload=(cid,label,path)) for cid,label,path in inputs],out,jobs=args.jobs,threads_per_job=args.threads_per_job,function=segmentation_case,lookup=lookup)]
    chart_ids=list(dict.fromkeys((*ANCHORS,*args.extra_chart)))
    unknown=set(chart_ids)-lookup.keys()
    if unknown:parser.error('Charts absent from fixed manifest: '+','.join(sorted(unknown)))
    mirrors=[row for _,row in run_charts([dict(id=cid) for cid in chart_ids],out,jobs=args.jobs,threads_per_job=args.threads_per_job,function=mirror_case,lookup=lookup,strength=args.strength,evidence_name=args.evidence_name)]
    mirrors.sort(key=lambda row: chart_ids.index(row['chart']))
    cases.sort(key=lambda row: next(i for i,(cid,label,_) in enumerate(inputs) if cid==row['chart'] and label==row['input']))
    result=dict(strength=args.strength,segmentationCases=cases,mirrorCases=mirrors,acceptedTransactionMirrorCases=sum(x['acceptedTransactionsExercisedBoth'] for x in mirrors),allSegmentationInvariant=all(x['segmentationInvariant'] for x in cases),allMetersSymmetric=all(x['meterSymmetric'] for x in mirrors),allReturnedCheckpointsSymmetric=all(x['returnedCheckpointSymmetric'] for x in mirrors),completedSearches=sum(x['bothSearchesCompleted'] for x in mirrors),allCompletedSearchesSymmetric=bool(any(x['bothSearchesCompleted'] for x in mirrors) and all(x['returnedCheckpointSymmetric'] for x in mirrors if x['bothSearchesCompleted'])),blockedMirrorCases=sum(not x['redPrerequisitePassed'] for x in mirrors),allRefinementGoalsCleared=all(x['bothCompleted'] for x in mirrors),generationFallback=False,jobs=args.jobs,threadsPerJob=args.threads_per_job)
    atomic_json(out/(args.evidence_name+'.json'),result);print(json.dumps(result,ensure_ascii=False))


if __name__=='__main__':main()
