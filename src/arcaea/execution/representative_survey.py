"""Select a fixed stratified AFF survey and summarize all failures without repair."""
import argparse
import bisect
from collections import Counter, defaultdict
import csv
import gzip
import json
import math
from pathlib import Path
import re
from arcaea.app.pipeline import configuration
from arcaea.common.paths import ROOT

REQUIRED=('abstrusedilemma:future','acheron:future','farawaylight:future','stasis:future','arghena:future')
QUOTAS={7:4,8:6,9:10,10:12,11:8,12:2}


def aff_features(path):
    text=Path(path).read_text();fast=static=wide=0;arcs=0
    for match in re.finditer(r'\barc\(([^)]*)\)',text):
        fields=match.group(1).split(',')
        if len(fields)<10 or fields[9].strip()!='false':continue
        try:a,b,x,y,yy,zz=map(float,(fields[0],fields[1],fields[2],fields[3],fields[5],fields[6]))
        except ValueError:continue
        arcs+=1;d=math.hypot(y-x,(zz-yy)*4.5/8.5)
        fast+=0<b-a<=100 and d>.5;static+=d<1e-8;wide+=d>=.75
    tempo=[float(m.group(1)) for m in re.finditer(r'\btiming\([^,]+,([^,]+),',text)]
    return dict(presses=len(re.findall(r'(?<![\w])\(-?\d+,\d+\)',text))+text.count('arctap('),holds=text.count('hold('),arcs=arcs,fastSnakes=fast,staticArcs=static,wideSnakes=wide,stopOrReverse=sum(x<=0 for x in tempo))


def select(out):
    items=json.loads((ROOT/'data/corpus.json').read_text());catalog=json.loads(Path(configuration()['catalog']).read_text())
    labels={f"{x['song_id']}:{x['difficulty']}":x['constant'] for x in catalog}
    records={x['id']:dict(item=x,constant=labels[x['id']],kind=x['id'].rsplit(':',1)[1],features=aff_features(x['path'])) for x in items}
    selected=set(REQUIRED);reasons={x:['user-required'] for x in REQUIRED}
    for cid,r in records.items():
        if r['kind']=='inscribed':selected.add(cid);reasons.setdefault(cid,[]).append('INS coverage')
    for kind in ('beyond','eternal'):
        pool=sorted((cid for cid,r in records.items() if r['kind']==kind),key=lambda cid:(records[cid]['constant'],cid))
        for fraction in (0,1/3,2/3,1):
            cid=pool[round(fraction*(len(pool)-1))];selected.add(cid);reasons.setdefault(cid,[]).append(f'{kind} level stratum')
    for band,quota in QUOTAS.items():
        pool=sorted(cid for cid,r in records.items() if int(r['constant'])==band)
        keys=tuple(next(iter(records.values()))['features'])
        ranges={k:max(1,max(records[x]['features'][k] for x in pool)-min(records[x]['features'][k] for x in pool)) for k in keys}
        def distance(a,b):
            x,y=records[a],records[b]
            return sum(((x['features'][k]-y['features'][k])/ranges[k])**2 for k in keys)+(x['constant']-y['constant'])**2+(x['kind']!=y['kind'])
        while sum(int(records[x]['constant'])==band for x in selected)<min(quota,len(pool)):
            existing=[x for x in selected if int(records[x]['constant'])==band]
            cid=max((x for x in pool if x not in selected),key=lambda x:(min((distance(x,y) for y in existing),default=sum(records[x]['features'].values())),x))
            selected.add(cid);reasons[cid]=[f'level-{band} AFF geometry diversity']
    assert 30<=len(selected)<=50
    out.mkdir(parents=True,exist_ok=True)
    chosen=sorted(selected);manifest=[records[x]['item'] for x in chosen]
    (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    metadata=dict(format='representative-aff-survey/1',count=len(chosen),required=list(REQUIRED),levelCounts=dict(Counter(int(records[x]['constant']) for x in chosen)),typeCounts=dict(Counter(records[x]['kind'] for x in chosen)),selection='Required cases + all INS + BYD/ETR level quantiles + farthest AFF-geometry coverage inside each integer difficulty band',labelPolicy='Official constants used only for selecting the manifest; never passed into solve/refine or used as an objective',charts=[dict(id=x,constant=records[x]['constant'],kind=records[x]['kind'],features=records[x]['features'],reasons=reasons[x]) for x in chosen])
    (out/'selection.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2)+'\n');print(json.dumps({k:metadata[k] for k in ('count','levelCounts','typeCounts')}))


def point_at(c,t):
    path=c['path'];i=bisect.bisect_right([k['timeMs'] for k in path],t)
    if i==0:return path[0]['point']
    if i==len(path):return path[-1]['point']
    a,b=path[i-1],path[i];r=(t-a['timeMs'])/(b['timeMs']-a['timeMs']);return [x+r*(y-x) for x,y in zip(a['point'],b['point'])]


def arc_target(o,t):
    g=o['geometry'];u=max(0,min(1,(t-o['timeMs'])/(o['endMs']-o['timeMs']))) if o['endMs']!=o['timeMs'] else 0
    def ease(k):return math.sin(u*math.pi/2) if k=='i' else 1-math.cos(u*math.pi/2) if k=='o' else u*u*(3-2*u) if k=='b' else u
    curve=g['curve'];x=y='s'
    if curve=='b':x=y='b'
    elif curve=='si':x='i'
    elif curve=='so':x='o'
    elif len(curve)==4:x,y=curve[1],curve[3]
    return [g['x0']+(g['x1']-g['x0'])*ease(x),(1+4.5*(g['y0']+(g['y1']-g['y0'])*ease(y)))/8.5]


def classify_region(region,events,contacts,objects,actual,phase,speed_limit):
    a,b=region['startMs'],region['endMs'];facets=set();members=[contacts[x] for x in region['contacts'] if x in contacts]
    relevant=[e for e in events if e['finger']==region['finger'] and e['startMs']<=b and e['endMs']>=a]
    if any(e['freeTransferLowerBound'] for e in relevant):facets.add('free-transfer-calendar')
    for c in members:
        if c.get('pressSource') and c['startMs']+2*phase>=a:facets.add('discrete-entry')
        duties=sorted((objects[x] for x in actual[c['id']] if x in objects and objects[x]['kind'] in ('arc','hold')),key=lambda o:o['timeMs'])
        for o in duties:
            if o['kind']!='arc' or o['timeMs']>b or o['endMs']<a:continue
            lo=max(a,c['startMs'],o['timeMs']);hi=min(b,c['endMs'],o['endMs'])
            if hi<=lo:continue
            times=[lo,(lo+hi)/2,hi]
            following=all(abs(point_at(c,t)[0]-arc_target(o,t)[0])<=1.9/8.5 and abs(point_at(c,t)[1]-arc_target(o,t)[1])<=2.5/8.5 for t in times)
            source_speed=max(math.dist(arc_target(o,u),arc_target(o,v))*1000/(v-u) for u,v in zip(times,times[1:]))
            if source_speed>speed_limit and following:facets.add('authored-fast-following')
            if c['startMs']>o['timeMs']+phase:facets.add('late-control-entry')
        for before,after in zip(duties,duties[1:]):
            if a<=after['timeMs']<=b and abs(after['timeMs']-before['endMs'])<=2*phase:
                if before['kind']=='arc':g=before['geometry'];tail=[g['x1'],(1+4.5*g['y1'])/8.5]
                else:tail=before['point']
                if math.dist(tail,after['point'])>1.9/8.5:facets.add('continuous-unit-seam')
        if c['id'].startswith('lns/') or any(x in c.get('method','').lower() for x in ('repair','lns','closure','visit','oscillation','reacquisition','refresh','reentry','source-window-control-calendar','source-window-joined-control','source-window-exclusive-curve')):facets.add('repair-generated-path')
    order=('free-transfer-calendar','discrete-entry','authored-fast-following','continuous-unit-seam','repair-generated-path')
    primary=next((x for x in order if x in facets),'within-control-path')
    return dict(primary=primary,facets=sorted(facets),finger=region['finger'],startMs=a,endMs=b,contacts=region['contacts'],triggerKinds=dict(Counter(e['kind'] for e in relevant)))


def normal_motion_audit(before,after,*,eco_contacts=None):
    regions=before.get('executionQualityMeasurements',{}).get('motionReview',{}).get('yellowRegions',[])
    def allowed(finger,t):return any(r['finger']==finger and r['startMs']-1e-7<=t<=r['endMs']+1e-7 for r in regions)
    old={c['id']:c for c in before['contacts']};new={c['id']:c for c in after['contacts']};geometry_bad=False
    if old.keys()!=new.keys():return dict(normalGeometryChanged=True,outsideSpeedIncreased=True,scope='contact topology changed')
    for cid,c in old.items():
        d=new[cid]
        if c['finger'] not in ('L.index','R.index') and c != d:geometry_bad=True
        if (c['finger']!=d['finger'] or c['startMs']!=d['startMs'] or c['endMs']!=d['endMs']) and cid not in (eco_contacts or {}):geometry_bad=True
        for t in {k['timeMs'] for x in (c,d) for k in x['path']}:
            if not allowed(c['finger'],t) and math.dist(point_at(c,t),point_at(d,t))>1e-7:geometry_bad=True
    def routes(plan):
        result={}
        for finger in {c['finger'] for c in plan['contacts']}:
            cs=sorted((c for c in plan['contacts'] if c['finger']==finger),key=lambda c:c['startMs']);path=[]
            for c in cs:
                for k in c['path']:
                    if path and k['timeMs']==path[-1]['timeMs']:continue
                    path.append(k)
            result[finger]=path
        return result
    a,b=routes(before),routes(after);worst=0;energy0=energy1=0
    for finger in a:
        if not a[finger] or not b.get(finger):continue
        times0=[k['timeMs'] for k in a[finger]];times1=[k['timeMs'] for k in b[finger]]
        cuts=sorted(set(times0+times1+[t for r in regions if r['finger']==finger for t in (r['startMs'],r['endMs'])]))
        def speed(path,times,t):
            i=bisect.bisect_right(times,t)
            if i==0 or i==len(path):return 0
            dt=times[i]-times[i-1]
            return math.dist(path[i-1]['point'],path[i]['point'])*1000/dt if dt>0 else float('inf')
        for lo,hi in zip(cuts,cuts[1:]):
            if hi<=lo or allowed(finger,(lo+hi)/2):continue
            v0=speed(a[finger],times0,lo);v1=speed(b[finger],times1,lo);worst=max(worst,v1-v0);energy0+=v0*v0*(hi-lo)/1000;energy1+=v1*v1*(hi-lo)/1000
    return dict(normalGeometryChanged=geometry_bad,outsideSpeedIncreased=worst>1e-7,maximumOutsideSpeedIncrease=worst,outsideMotionBefore=energy0,outsideMotionAfter=energy1,scope='Independent comparison against the ORIGINAL pre-refinement regions across all outer calls; straight offscreen transfers remain lower bounds')


def hand_violation_context(issue, contacts, objects, report, phase):
    """Observed timing/context only; not a proof of feasibility or causation."""
    refs = issue.get('sources', [])
    obj = next((objects[x] for x in refs if x in objects), None)
    wrong = next((contacts[x] for x in refs if x in contacts), None)
    time = issue['startMs']
    hand = issue.get('requiredHand')
    active = [c for c in contacts.values() if c['finger'].split('.')[0] == hand and c['startMs'] <= time < c['endMs']]
    planned = [c for c in contacts.values() if obj and c['finger'].split('.')[0] == hand and obj['id'] in c.get('sources', [])]
    planned_ids = {c['id'] for c in planned}
    future = sorted((c for c in planned if c['startMs'] > time), key=lambda c: c['startMs'])
    facets = []
    if not active:
        facets.append('required-hand-not-active')
    if any(c['id'] in planned_ids for c in active):
        facets.append('declared-required-controller-active')
    actual_downs = [h for h in report.get('timelineAudit', {}).get('physicalInputConsumptions', []) if wrong and h['contact'] == wrong['id'] and 0 <= time - h['timeMs'] <= 8 + 1e-7]
    if actual_downs:
        facets.append('actual-scoring-down-dwell')
    if obj and abs(time - obj['endMs']) <= phase:
        facets.append('source-tail-within-phase')
    if obj and abs(time - obj['timeMs']) <= phase:
        facets.append('source-head-within-phase')
    boundaries = [e for e in report.get('timelineAudit', {}).get('dye', []) if abs(e['timeMs'] - time) <= phase and e['kind'] in ('proximity-release', 'colorless-group-end', 'group-protection', 'group-cooldown-clear', 'cooldown-start', 'protected-up')]
    if boundaries:
        facets.append('near-dye-or-group-boundary')
    acquisition = issue.get('subtype') == 'wrong-hand-acquisition'
    if 'actual-scoring-down-dwell' in facets:
        root = 'scoring-input-color-clearance'
    elif not active:
        root = 'required-hand-first-arrival' if future else 'required-hand-idle-or-unscheduled-duty'
    elif acquisition and ('source-tail-within-phase' in facets or boundaries):
        root = 'active-controller-color-boundary-overlap'
    elif acquisition:
        root = 'active-controller-color-overlap'
    else:
        root = 'active-controller-judgment-competition'
    return dict(root=root, subtype=issue.get('subtype'), timeMs=time, source=None if obj is None else obj['id'], wrongContact=None if wrong is None else wrong['id'], requiredHand=hand, activeRequiredContacts=[c['id'] for c in active], actualInputConsumptions=actual_downs, futurePlannedControllers=[dict(contact=c['id'], startMs=c['startMs'], delayMs=c['startMs']-time, declaredPressSource=c.get('pressSource')) for c in future[:3]], sourceHeadOffsetMs=None if obj is None else time-obj['timeMs'], sourceTailOffsetMs=None if obj is None else obj['endMs']-time, nearbyDyeBoundaries=boundaries, facets=facets)


def hand_violation_events(report,contacts,objects,hands):
    """Count actual events separately from public E007 hand/color pairs."""
    pairs=defaultdict(lambda:dict(acquisitionTimes=[],wrongJudgments=0,judgmentSources=set()))
    def wrong(contact,color):
        required=hands.get(str(color));return required is not None and contacts[contact]['finger'].split('.')[0]!=required
    for event in report['timelineAudit']['dye']:
        if event['kind']=='acquire' and wrong(event['contact'],event['color']):
            pairs[event['contact'],event['color']]['acquisitionTimes'].append(event['timeMs'])
    for hit in report['judgmentHits']:
        obj=objects[hit['source']]
        if obj['kind']!='arc':continue
        color=int(obj['geometry']['color'])
        if wrong(hit['contact'],color):
            item=pairs[hit['contact'],color];item['wrongJudgments']+=1;item['judgmentSources'].add(hit['source'])
    rows=[dict(contact=contact,color=color,acquisitionTimes=v['acquisitionTimes'],wrongJudgments=v['wrongJudgments'],judgmentSources=sorted(v['judgmentSources'])) for (contact,color),v in sorted(pairs.items())]
    assert len(rows)==sum(x['rule']=='E007' for x in report['issues']), 'Actual event pairs must reconcile with native E007'
    return dict(pairs=rows,acquisitions=sum(len(x['acquisitionTimes']) for x in rows),judgments=sum(x['wrongJudgments'] for x in rows),repeatedPairs=sum(len(x['acquisitionTimes'])+x['wrongJudgments']>1 for x in rows))


def analyze(out):
    from arcaea.execution.corpus_runner import refinement_shape_audit
    summary=json.loads((out/'run/summary.json').read_text());selection=json.loads((out/'selection.json').read_text());assert summary['visited']==selection['count']
    labels={x['id']:x for x in selection['charts']};hard=Counter();hard_charts=Counter();subtypes=Counter();yellow=Counter();yellow_charts=defaultdict(set);facets=Counter();table=[];details=[];rejection_reasons=Counter();families=Counter();accepted_families=Counter();window_widths=[];construction_reasons=Counter();construction_families=Counter();construction_seconds=0.;composition_regions=0;caller_rollbacks=0
    hand_contexts=[];hand_roots=Counter();hand_root_charts=defaultdict(set);fixed_gate_metrics=Counter();hand_events=[]
    protocol=json.loads((out/'run/protocol.json').read_text());hands=protocol['rules']['execution.json']['arcHandAssignment']['colorToHand']
    for row in summary['rows']:
        cid=row['id'];slug=cid.replace(':','--');metadata=labels[cid]
        if 'error' in row:
            table.append(dict(id=cid,constant=metadata['constant'],type=metadata['kind'],error=row['error']));hard['runtime-error']+=1;hard_charts['runtime-error']+=1;continue
        p=json.load(gzip.open(out/'run/plans'/(slug+'.json.gz'),'rt'));source=json.load(gzip.open(out/'run/judgment'/(slug+'.json.gz'),'rt'))
        objects={o['id']:o for o in source['objects']};contacts={c['id']:c for c in p['contacts']};actual=defaultdict(set)
        observed=hand_violation_events(p['report'],contacts,objects,hands);hand_events.append(dict(chart=cid,**observed))
        for h in p['report']['judgmentHits']:actual[h['contact']].add(h['source'])
        for rule,n in row['rules'].items():hard[rule]+=n;hard_charts[rule]+=1
        subtypes.update(row['e007Subtypes'])
        if row['ambiguities']:hard['dye-ambiguity']+=row['ambiguities'];hard_charts['dye-ambiguity']+=1
        review=p['executionQualityMeasurements']['motionReview'];regional=[]
        for issue in p['report']['issues']:
            if issue['rule'] == 'E007':
                context=hand_violation_context(issue,contacts,objects,p['report'],review['phaseMs'])
                hand_contexts.append(dict(chart=cid,**context));hand_roots[context['root']]+=1;hand_root_charts[context['root']].add(cid)
        window_widths.extend(r['endMs']-r['startMs'] for r in review['yellowRegions'])
        proof_rounds=[(r['proof'],r.get('applied',False)) for r in p.get('generation',{}).get('freshRefinementAudit',[]) if 'proof' in r]
        if not proof_rounds:proof_rounds=[(p['trajectoryRefinement'],True)]
        for proof,outer_applied in proof_rounds:
            for built in proof.get('candidateConstruction',[]):
                construction_families[built.get('family','unknown')]+=1;construction_seconds+=built.get('seconds',0.)
                if built.get('status')!='physically-clearing-proposal':construction_reasons[built.get('reason',built.get('status','unspecified'))]+=1
            for witness in proof.get('audit',[]):
                fixed_gate_metrics.update(x['metric'] for x in witness.get('fixedPhysicalGate',{}).get('failures',[]))
                names=witness.get('operatorFamilies') or [witness.get('family','unknown')]
                for family in names:families[family]+=1
                if witness.get('status')=='accepted' and outer_applied:
                    for family in names:accepted_families[family]+=1
                    composition_regions+=len(witness.get('targetRegions',[witness.get('region')]))
                else:
                    reason=witness.get('reason','unspecified');gate=witness.get('nominalGate',{});reason=gate.get('originalReplayReason') or reason
                    if witness.get('status')=='accepted' and not outer_applied:reason='caller-original-scope-rollback';caller_rollbacks+=1
                    rejection_reasons[reason]+=1
        for region in review['yellowRegions']:
            item=classify_region(region,review['yellowEvents'],contacts,objects,actual,review['phaseMs'],review['peakSpeedThreshold']);regional.append(item);yellow[item['primary']]+=1;yellow_charts[item['primary']].add(cid);facets.update(item['facets'])
        stages=row['motionStages'];before=next(x for x in stages if x['stage']=='before-local-refinement');after=stages[-1];generated=stages[0]
        record=dict(id=cid,constant=metadata['constant'],type=metadata['kind'],redLineClear=row['redLineClear'],hardRules=json.dumps(row['rules'],sort_keys=True),e007Subtypes=json.dumps(row['e007Subtypes'],sort_keys=True),coverage=row['coverage'],ambiguities=row['ambiguities'],yellowBefore=before['yellowRegions'],yellowAfter=after['yellowRegions'],peakBefore=before['peakSpeed'],peakAfter=after['peakSpeed'],motionBefore=before['motionDemand'],motionAfter=after['motionDemand'],refinementStatus=row['refinementStatus'],refinementCompleted=row['refinementCompleted'],runtimeError='',softwareAccepted=row['softwareAccepted'])
        record.update(e007ObservedAcquisitions=observed['acquisitions'],e007ObservedJudgments=observed['judgments'],e007RepeatedPairs=observed['repeatedPairs'])
        record['peakRegression']=before['peakSpeed'] is not None and after['peakSpeed'] is not None and after['peakSpeed']>before['peakSpeed']+1e-7
        record['motionRegression']=before['motionDemand'] is not None and after['motionDemand'] is not None and after['motionDemand']>before['motionDemand']+1e-7
        record['legalityRepairPeakIncrease']=generated['peakSpeed'] is not None and before['peakSpeed'] is not None and before['peakSpeed']>generated['peakSpeed']+1e-7
        initial=json.load(gzip.open(out/'run/stages'/(slug+'.before-refine.json.gz'),'rt'));normal_audit=refinement_shape_audit(initial,p,p.get('trajectoryRefinement',{}).get('appliedEcoMoves',[]));record.update(normalGeometryChanged=normal_audit['normalGeometryChanged'],outsideSpeedIncreased=normal_audit['outsideSpeedIncreased']);table.append(record);details.append(dict(id=cid,regions=regional,stages=stages,normalMotionAudit=normal_audit,refinement=p['trajectoryRefinement']))
    report=dict(rulesRevision=protocol['rules']['execution.json']['revision'],count=summary['visited'],runtimeErrors=summary['errors'],redLineClear=summary['redLineClean'],yellowLineClear=summary['yellowLineClear'],softwareAccepted=summary['softwareAccepted'],historicalContacts=False,frozenOutputFallback=False,hardErrors=[dict(rule=k,events=n,charts=hard_charts[k]) for k,n in hard.most_common()],e007Subtypes=dict(subtypes),yellowRootDistribution=[dict(root=k,regions=n,charts=len(yellow_charts[k])) for k,n in yellow.most_common()],overlappingYellowFacets=dict(facets),normalGeometryRegressions=sum(x.get('normalGeometryChanged',False) for x in table),outsideSpeedRegressions=sum(x.get('outsideSpeedIncreased',False) for x in table),peakRegressions=sum(x.get('peakRegression',False) for x in table),motionRegressions=sum(x.get('motionRegression',False) for x in table),incompleteRefinements=sum(not x.get('refinementCompleted',False) for x in table),legalButIncomplete=sum(x.get('redLineClear',False) and not x.get('refinementCompleted',False) for x in table),refinementStatuses=dict(Counter(x.get('refinementStatus','runtime-error') for x in table)),operatorProposals=dict(families),operatorAccepted=dict(accepted_families),operatorRejections=dict(rejection_reasons),candidateConstructionFamilies=dict(construction_families),candidateConstructionRejections=dict(construction_reasons),candidateConstructionSeconds=construction_seconds,fullyClearedTargetRegions=composition_regions,callerScopeRollbacks=caller_rollbacks,operatorCountScope="Complete transactions containing each family; composed target regions counted separately; historical outputs expose only their retained audits",maximumYellowNeighborhoodMs=max(window_widths,default=0),charts=table,scope='Primary root labels are reproducible geometry/audit-based attribution hypotheses, not a proof of human impossibility; overlapping facets retained')
    assert sum(hand_roots.values()) == hard.get('E007',0)
    report['fixedPhysicalGateMetrics']=dict(fixed_gate_metrics)
    report['fixedPhysicalGateCountScope']='Failed metrics before native replay; one proposal may fail multiple metrics. No acceptance gate is relaxed.'
    report['e007ContextDistribution']=[dict(context=k,events=n,charts=len(hand_root_charts[k])) for k,n in hand_roots.most_common()]
    report['e007ObservedEvents']=dict(acquisitions=sum(x['acquisitions'] for x in hand_events),judgments=sum(x['judgments'] for x in hand_events),repeatedPairs=sum(x['repeatedPairs'] for x in hand_events),scope='Actual acquisition episodes and stable consumed judgment IDs. Additional diagnostics only; native zero-E007 acceptance is unchanged.')
    report['hardErrorCountScope']='Native issues as emitted. E007 is deduplicated per physical contact/color pair and classified by its first acquisition/otherwise judgment evidence; e007ObservedEvents separately counts every wrong acquisition and consumed judgment.'
    (out/'e007-observed-events.json').write_text(json.dumps(dict(scope=report['e007ObservedEvents']['scope'],charts=hand_events),ensure_ascii=False,indent=2)+'\n')
    (out/'e007-contexts.json').write_text(json.dumps(dict(scope='Observed Source timing, physical controller presence and nearby dye events. Primary context labels are attribution hypotheses; declared source membership is diagnostic only and never authorizes a hand.',cases=hand_contexts),ensure_ascii=False,indent=2)+'\n')
    (out/'findings.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n');(out/'region-attribution.json').write_text(json.dumps(details,ensure_ascii=False,indent=2)+'\n')
    fields=list(dict.fromkeys(k for r in table for k in r))
    with (out/'chart-comparison.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fields);writer.writeheader();writer.writerows(table)
    print(json.dumps({k:v for k,v in report.items() if k!='charts'},ensure_ascii=False))


def compare(out,baseline):
    current=json.loads((out/'findings.json').read_text());previous=json.loads((baseline/'findings.json').read_text());old={x['id']:x for x in previous['charts']};rows=[]
    old_stages={r['id']:r.get('motionStages',[]) for r in json.loads((baseline/'run/summary.json').read_text())['rows']}
    new_stages={r['id']:r.get('motionStages',[]) for r in json.loads((out/'run/summary.json').read_text())['rows']}
    rule_changes=Counter()
    for row in current['charts']:
        before=old[row['id']];item=dict(id=row['id'],previousRed=before.get('redLineClear'),currentRed=row.get('redLineClear'),previousAccepted=before.get('softwareAccepted'),currentAccepted=row.get('softwareAccepted'))
        a=json.loads(before.get('hardRules','{}'));b=json.loads(row.get('hardRules','{}'));delta={k:b.get(k,0)-a.get(k,0) for k in sorted(a.keys()|b.keys()) if b.get(k,0)!=a.get(k,0)};rule_changes.update(delta)
        item.update(hardEventsPrevious=sum(a.values()),hardEventsCurrent=sum(b.values()),hardRuleChanges=json.dumps(delta,sort_keys=True),coveragePrevious=before.get('coverage'),coverageCurrent=row.get('coverage'),ambiguitiesPrevious=before.get('ambiguities'),ambiguitiesCurrent=row.get('ambiguities'))
        for suffix,key in [('Acquisitions','e007ObservedAcquisitions'),('Judgments','e007ObservedJudgments')]:
            a,b=before.get(key),row.get(key);item['e007'+suffix+'Previous']=a;item['e007'+suffix+'Current']=b;item['e007'+suffix+'Change']=b-a if a is not None and b is not None else None
        for label,key in [('peak','peakAfter'),('motion','motionAfter')]:
            a,b=before.get(key),row.get(key);item[label+'Previous']=a;item[label+'Current']=b;item[label+'Increased']=a is not None and b is not None and b>a+max(1e-7,abs(a)*1e-9);item[label+'ChangePercent']=100*(b-a)/a if a and b is not None else None
        first=None
        for a,b in zip(old_stages[row['id']],new_stages[row['id']]):
            x,y=a.get('peakSpeed'),b.get('peakSpeed')
            if first is None and x is not None and y is not None and y>x+max(1e-7,abs(x)*1e-9):first=b['stage']
        item['peakIncreaseFirstObservedStage']=first
        rows.append(item)
    report=dict(previousRules=previous.get('rulesRevision','from baseline protocol'),currentRules=current['rulesRevision'],scope='Fresh AFF regeneration comparisons. Peak/M use the same path integral; hotspot counts are not compared across diagnostic enumeration changes. First observed stage is an audit location, not proof of root cause. Native bounded search can select different incumbents.',hardRuleChanges=dict(rule_changes),redRegressions=sum(bool(x['previousRed']) and not x['currentRed'] for x in rows),peakIncreases=sum(x['peakIncreased'] for x in rows),motionIncreases=sum(x['motionIncreased'] for x in rows),acceptanceRegressions=sum(bool(x['previousAccepted']) and not x['currentAccepted'] for x in rows),rows=rows)
    (out/'cross-revision-comparison.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    with (out/'cross-revision-comparison.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,list(rows[0]));writer.writeheader();writer.writerows(rows)
    print(json.dumps({k:v for k,v in report.items() if k!='rows'},ensure_ascii=False))


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('action',choices=['select','analyze','compare']);parser.add_argument('--out',type=Path,required=True);parser.add_argument('--baseline',type=Path);args=parser.parse_args()
    if args.action=='compare':
        if args.baseline is None:parser.error('--baseline is required for compare')
        compare(args.out,args.baseline)
    else:(select if args.action=='select' else analyze)(args.out)


if __name__=='__main__':main()
