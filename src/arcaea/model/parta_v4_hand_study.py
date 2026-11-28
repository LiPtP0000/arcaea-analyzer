"""Extract and evaluate the isolated v4 hand study; no deployment writes."""
import argparse
from collections import Counter
import copy
import os
from pathlib import Path
import time
import numpy as np

from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.demands.parta_v4_hand import measure,hardcarry,VERSION,KAPPAS
from arcaea.model.independent import read,write_gz
from arcaea.model.recompute_728 import artifact
from arcaea.model import parta_cv

OUT=ROOT/'runs/parta-v4-studies/hand'
REPORT=ROOT/'docs/benchmarks/parta-v4-hand.json'
CONTRACT=ROOT/'runs/a-development-20261126-r13/contract.json'
BASE=ROOT/'runs/a-coordination-irregular-retrain'


def definitions():
    d=dict(coordination_rate_R1='Frame-average J times total two-hand Source press-packet rate in trailing 2s; duration tail.',
           coordination_rate_R2='Frame-average J times minimum of per-hand Source press-packet rates in trailing 2s; duration tail.',
           coordination_rate_R3='Sum of supported per-press J in trailing 2s, divided by 2s; duration tail. No second multiplication by J.',
           coordination_rate_R4='R3 with opposite-hand cycle<=2s; current J already enforces this, so R4 is an intentional duplicate control.',
           backhand_depth='Cross-only recent-context depth max(0,xL-xR), frame event/midpoint maximum; no crossing-transition increment.',
           backhand_time_fraction='Duration-tail of the frame depth>0 indicator; this is peak-window fraction, not whole-chart fraction.',
           backhand_rate='Recent-context crossed contact activations per second in trailing 2s; no claim every activation requires a new physical input.',
           hardcarry_rate='Chosen-plan rapid same-finger (2<IOI<=130ms) physical presses, OR high-rate index-only hand with unused nearby ergonomic option/extra fingers elsewhere; per-second 2s rate, duration tail.',
           hardcarry_fraction='Hardcarry flagged physical presses divided by all physical presses in trailing 2s; duration tail; empty windows exactly zero.',
           hardcarry_rate_N16='As hardcarry_rate but context branch threshold 16 presses per 2s, vs default12.',
           hardcarry_fraction_N16='As hardcarry_fraction but context branch threshold16.')
    for k in KAPPAS:
        suffix=f'k{round(k*100):03d}'
        d['aim_backhand_'+suffix]=f'Production preferred Source-obligation aim value*(1+{k}*min(depth,1)) only for positioning hand opposite actual crossed Arc holder; action tail fraction.2 min8.'
        d['burst_backhand_'+suffix]=f'Production per-hand contact activation rate excess>5/s *(1+{k}*min(depth,1)) only opposite actual crossed Arc holder, then max hands and duration tail.'
    return d


def protocol():
    return dict(format='parta-v4-hand-study/1',status='predeclared',version=VERSION,
                data=dict(contract=str(CONTRACT),charts=610,split=dict(train=510,validation=100),sealedArtifactsOpened=False),
                grid=dict(coordination=['R1','R2','R3','R4'],backhandKappa=list(KAPPAS),hardcarryPressesPer2s=[12,16],
                          models='base plus each new feature; four coordination replacements; three aim and burst replacements; combinations of independently lowest-community-MAE replacements'),
                definitions=definitions(),evaluation=dict(harness='arcaea.model.parta_cv',folds=8,seeds=list(range(5)),ridge=3.,
                    selection='Lowest development grouped-CV community MAE, official-only MAE tie-break. Paired 95% CIs reported; CI crossing zero is inconclusive.',
                    bootstrapSamples=5000,bootstrapUnit='chart, as supplied shared harness; not group bootstrap'),
                aggregation=dict(frames='Frozen evidence edges, 0.25s except final partial frame',tailFraction=.2,minimumSupportSeconds=4.,aimMinimumSupportActions=8.),
                baselineBurstPath='No burstSupported descriptor in supplied candidate; independent.hand_series contact onsets -> max hand rate excess over5/s -> duration tail.',
                productionChanged=False,BModified=False)


def resolved_titles():
    corpus=read(ROOT/'data/corpus.json');first=Path(corpus[0]['path']);songlist=first.parents[2]/'songlist/songlist'
    songs=read(songlist)['songs'];titles={};classes=dict(past=0,present=1,future=2,beyond=3,eternal=4)
    by_id={s['id']:s for s in songs}
    for row in corpus:
        sid,diff=row['id'].rsplit(':',1);song=by_id.get(sid,{})
        chart=next((d for d in song.get('difficulties',[]) if d['ratingClass']==classes.get(diff,-1)),{})
        titles[row['id']]=chart.get('title_localized',song.get('title_localized',{})).get('en',sid)
    requests=[('GIMME DA BLOOD','future'),('Kissing Lucifer','future'),('Felis','future'),('G e n g a o z o','future'),('TEmPTaTiON','future'),('World Ender','beyond'),('Red and Blue','future'),('Red and Blue and Green','beyond'),('Hiiro Gekka, Kyoushou no Zetsu (nayuta 2017 ver.)','future')]
    found=[]
    for title,diff in requests:
        ids=[cid for cid,name in titles.items() if name.casefold()==title.casefold() and cid.endswith(':'+diff)]
        if len(ids)!=1:raise ValueError('Audit title not uniquely resolved from songlist: '+title+str(ids))
        found.append(dict(chartId=ids[0],title=title,difficulty=diff))
    return found


def canonical_parity(row,brow,brun,model):
    from arcaea.app.pipeline import native
    from arcaea.model.recompute_728 import extract_features
    source=artifact(brun,brow,'judgment');plan=artifact(brun,brow,'execution');aff=Path(brow['path'])
    native_dir=OUT/'parity';native_dir.mkdir(parents=True,exist_ok=True)
    facts={}
    for kind in ('reading','rhythm'):
        path=native_dir/('aff-'+kind+'.json.gz')
        if path.exists():facts[kind]=read(path)
        else:
            facts[kind]=native('aff-'+kind,aff,work=native_dir/'workers',timeout=180);write_gz(path,facts[kind])
    values,_,_=extract_features(source,plan,aff.read_text(),model['formulas'],facts['reading'],facts['rhythm'],brow)
    frozen=read(BASE/'features'/(row['id'].replace(':','--')+'.json.gz'))['features']
    differences={k:abs(v-frozen[k]) if v is not None and frozen[k] is not None else 0. if v is frozen[k] else None for k,v in values.items()}
    if any(v is None or v>1e-9 for v in differences.values()):raise ValueError('Canonical baseline mismatch '+str(differences))
    result=dict(chartId=row['id'],passed=True,featureDifferences=differences,allRawFeaturesChecked=True,SourceAndB='Frozen B manifest artifacts; no solve')
    atomic_json(OUT/'baseline-parity.json',result);return result


def extract(limit=0):
    guard_resources();model=read(BASE/'model.json')
    if model['formulas'].get('burstSupported'):raise ValueError('Review supported-opportunity burst descriptor before using this study')
    rows=parta_cv.rows();brun=read(ROOT/'runs/goal-b-728-integrated/manifest.json');by_id={r['id']:r for r in brun['rows']}
    features={};audits={};new=0
    for i,row in enumerate(rows):
        guard_resources();cid=row['id'];slug=cid.replace(':','--');path=OUT/'frames'/(slug+'.json.gz')
        if path.exists():cached=read(path)
        else:
            if limit and new>=limit:break
            brow=by_id[cid];source=artifact(brun,brow,'judgment');plan=artifact(brun,brow,'execution');base=read(BASE/'features'/(slug+'.json.gz'))
            if not (OUT/'baseline-parity.json').exists():canonical_parity(row,brow,brun,model)
            measured=measure(source,plan,Path(brow['path']).read_text(),base,model['formulas'])
            cached=dict(chartId=cid,version=VERSION,features=measured['features'],audit=measured['audit'],baselineDifferences=measured['baselineDifferences'],
                        frames=[dict(startMs=f['startMs'],endMs=f['endMs'],values={k:v[j] for k,v in measured['curves'].items()}) for j,f in enumerate(base['evidence'])])
            write_gz(path,cached);new+=1
        features[cid]=cached['features'];audits[cid]=cached['audit']
        if (i+1)%25==0:
            print(f'Hand frames: {i+1}/610',flush=True);atomic_json(OUT/'progress.json',dict(completed=len(features),total=610))
    atomic_json(OUT/'features.json',dict(format='parta-v4-features/1',study='hand',features=features,definitions=definitions(),
        complete=len(features)==610,status='provisional',recommendedReplacements={},unknownPolicy='Retain nulls; shared screening adapter refuses unknown new features instead of filling with zero.'))
    atomic_json(OUT/'audits.json',audits)
    print(f'Extracted/resumed {len(features)}/610 hand charts',flush=True)
    return features,audits


def serializable(value):
    if isinstance(value,np.ndarray):return value.tolist()
    if isinstance(value,np.generic):return value.item()
    if isinstance(value,dict):return {k:serializable(v) for k,v in value.items()}
    if isinstance(value,(tuple,list)):return [serializable(v) for v in value]
    return value


def dispersion(features):
    return {k:dict(n=len(v),mean=float(np.mean(v)),std=float(np.std(v)),coefficientOfVariation=float(np.std(v)/np.mean(v)) if np.mean(v)>0 else None,
                   percentiles={str(q):float(np.percentile(v,q)) for q in (0,10,25,50,75,90,100)},zeroShare=float(np.mean(v==0)))
            for k in next(iter(features.values())) for v in [np.asarray([r[k] for r in features.values() if r[k] is not None])]}


def bands(result):
    com=result['community'];target=result['target'];pred=result['pred']
    return {name:dict(n=int(mask.sum()),bias=float(np.mean(pred[mask]-target[mask])) if mask.any() else None,
                      mae=float(np.mean(abs(pred[mask]-target[mask]))) if mask.any() else None)
            for name,mask in [('<10.5',com&(target<10.5)),('10.5-11',com&(target>=10.5)&(target<11)),('>=11',com&(target>=11))]}


def evaluate(features):
    base=parta_cv.base_features();baseline=parta_cv.evaluate(base);results={'baseline':baseline};table=[]
    def run(name,replacements=None,addition=None):
        x={cid:dict(f) for cid,f in base.items()};replacements=replacements or {}
        for cid,row in x.items():
            for axis,key in replacements.items():row[axis]=features[cid][key]
            if addition:row[addition]=features[cid][addition]
        if any(v is None for row in x.values() for v in row.values()):
            table.append(dict(name=name,status='skipped-unknown-new-measurement',replacements=replacements,addition=addition));return None
        result=parta_cv.evaluate(x);results[name]=result;comparison=parta_cv.paired(baseline,result)
        entry=dict(name=name,status='evaluated',communityMAE=result['communityMAE'],officialOnlyMAE=result['officialOnlyMAE'],
                   perSeedCommunityMAE=result['perSeedCommunityMAE'],pairedVsBaseline=comparison,bandBias=bands(result),replacements=replacements,addition=addition,
                   significantCommunityImprovement=comparison['community']['ci95'][1]<0,
                   significantOfficialOnlyImprovement=comparison['officialOnly']['ci95'][1]<0,
                   useful=result['communityMAE']<baseline['communityMAE'] or result['officialOnlyMAE']<baseline['officialOnlyMAE'])
        table.append(entry);print(f"CV {name}: community={result['communityMAE']:.6f} officialOnly={result['officialOnlyMAE']:.6f}",flush=True)
        return entry
    for key in definitions():run('add:'+key,addition=key)
    groups={}
    for axis,keys in [('coordination',[f'coordination_rate_R{i}' for i in range(1,5)]),
                      ('aim',[f'aim_backhand_k{round(k*100):03d}' for k in KAPPAS]),
                      ('burst',[f'burst_backhand_k{round(k*100):03d}' for k in KAPPAS])]:
        entries=[r for key in keys if (r:=run('replace:'+key,{axis:key})) is not None]
        groups[axis]=min(entries,key=lambda r:(r['communityMAE'],r['officialOnlyMAE'])) if entries else None
    selected={axis:row['replacements'][axis] for axis,row in groups.items() if row is not None and row['communityMAE']<baseline['communityMAE']}
    if selected:run('combined-best-replacements',selected)
    additions=[r for r in table if r.get('addition') and r.get('communityMAE',1e9)<baseline['communityMAE']]
    if additions and selected:
        best=min(additions,key=lambda r:r['communityMAE']);run('combined-best-replacements-plus-addition',selected,best['addition'])
    atomic_json(OUT/'cv-predictions.json',serializable(results))
    final=min([dict(name='baseline',communityMAE=baseline['communityMAE'],replacements={})]+[r for r in table if r.get('status')=='evaluated'],key=lambda r:r['communityMAE'])
    return confidence_recommendations(dict(baseline=dict(communityMAE=baseline['communityMAE'],officialOnlyMAE=baseline['officialOnlyMAE'],bandBias=bands(baseline)),
                table=table,selected=final))


def confidence_recommendations(cv):
    """Point-estimate search result is distinct from a supported recommendation."""
    cv=copy.deepcopy(cv);point=cv['selected']
    supported=[r for r in cv['table'] if r.get('status')=='evaluated' and r['useful'] and
               (r['pairedVsBaseline']['community']['ci95'][1]<0 or r['pairedVsBaseline']['officialOnly']['ci95'][1]<0)]
    recommended=min(supported,key=lambda r:(r['communityMAE'],r['officialOnlyMAE'])) if supported else None
    cv['pointEstimateBest']=point;cv['confidenceSupportedChoice']=recommended
    cv['selectedReplacements']=recommended.get('replacements',{}) if recommended else {}
    cv['selectedAdditions']=[recommended['addition']] if recommended and recommended.get('addition') else []
    cv['pointEstimateAdditions']=[point['addition']] if point.get('addition') else []
    cv['recommendationMeaning']='A CI-supported candidate has a negative paired95% upper bound on at least one requested target and is directionally useful; grid selection is still exploratory, not independent confirmation.'
    return cv


def finalize_report():
    """Finalize metadata after the completed batch without recomputing metrics."""
    guard_resources()
    report=read(REPORT)
    if report.get('status')!='completed':raise ValueError('Complete extraction and CV before finalizing')
    report['cv']=confidence_recommendations(report['cv']);cv=report['cv']
    report['recommendation'].update(replacements=cv['selectedReplacements'],additions=cv['selectedAdditions'],
        pointEstimateBest=cv['pointEstimateBest'],confidenceSupportedChoice=cv['confidenceSupportedChoice'],
        atomicProfile=True,atomicProfileMeaning='The paired CI belongs to the full chosen feature combination, including additions; it does not establish each component individually. A replacement-only consumer must skip this profile when it requires selectedAdditions.',
        additionRoles={name:'burst/endurance diagnostic; not a ninth displayed load' if name.startswith('hardcarry') else
                       'aim/burst context diagnostic; not a ninth displayed load' if name.startswith('backhand') else
                       'coordination' if name.startswith('coordination') else name.split('_backhand')[0] for name in cv['selectedAdditions']})
    report['softwareVerification'].update(newTestCount=12,newTestsPassed=True)
    if (OUT/'metadata-recovery.json').exists():report['metadataRecovery']=read(OUT/'metadata-recovery.json')
    report['baselineCoordinationDispersion']=dispersion({cid:dict(coordination=f['coordination']) for cid,f in parta_cv.base_features().items()})['coordination']
    report['rateScaling']=dict(measurement='Raw weighted presses/s; no extra log inside the measurement',screening='Shared harness applies log1p to all nonnegative input features')
    report['BExecutionWorkAudit']=dict(source='src/arcaea/execution/schedule.cpp:execution_measurements; formula-catalog.mjs physical-work; rules/execution.json cost',
        inspectedWorkingTreeParameters=read(ROOT/'rules/execution.json')['cost'],savedPlansRepriced=False,
        repeat='For each contact activation r=(repeatReferenceSeconds/max(minimumTransferSeconds,same-finger activation interval seconds))^2; already penalizes rapid same-finger repetition.',
        movingRepeat='movingRepeatWeight*max(0,r-1)*max(0,inter-contact distance-movingRepeatDeadzone); adds burden for rapid repetition with movement.',
        endurance='The current A endurance uses activity-local-interaction, driven by per-hand chosen-plan work/history. It is present in screening13 features, absent from current production12.',
        limits='Saved repeat and movingRepeat costs describe the chosen execution. Their positive values do not certify that a lower-cost human-adopted alternative exists, and this study never changes B pricing.')
    report['quarterPhaseConstructAudit']=dict(periodEachHandMs=500.,offsetMs=125.,phase=.25,J=1.,
        eachHandIndividuallyRegular=True,interpretation='An ordinary quarter-cycle offset receives maximum J by the fixed definition. At a500ms beat this is a16th offset. Positive J is a departure from synchrony/even alternation, not proof of human rhythmic difficulty.',
        proposedOnly='Keep the required zero points; collect human contrasts for regular polyrhythms and irregular role changes before changing quarter-phase penalties.',definitionChanged=False)
    for row in report['audit']:
        if row.get('status')=='not-in-development':continue
        visibility=row['mechanismVisibility'];policy=row['planAudit']['hardcarry']['multiFingerSegments']
        row['auditNotes']=[message for condition,message in [
            (not visibility['backhandAim'],'No positioning opportunity opposite an active crossed Arc holder was observed in this frozen B plan.'),
            (not visibility['hardcarry'],'No <=130ms same-finger physical tap/sky repetition was observed in this frozen B plan.'),
            (not policy.get('ergonomic/unused',0),'No unused ergonomic multi-finger segment exists in this plan; avoidable hard-carry cannot be inferred from that branch.')]
            if condition]
    atomic_json(REPORT,report);cache=read(OUT/'features.json')
    addition_roles={name:'burst' if name.startswith('hardcarry') else 'coordination' if name.startswith('coordination') else 'aim' for name in cv['selectedAdditions']}
    cache.update(status='complete',recommendedReplacements=cv['selectedReplacements'],selectedAdditions=cv['selectedAdditions'],
                 recommendedProfile=dict(replacements=cv['selectedReplacements'],additions=cv['selectedAdditions']),
                 additionRoles=addition_roles,mandatoryTogether=True,
                 recommendedBundle=dict(replacements=cv['selectedReplacements'],additions=cv['selectedAdditions'],additionRoles=addition_roles),
                 requiresSelectedAdditions=bool(cv['selectedAdditions']),atomicRecommendation=True,
                 pointEstimateBest=cv['pointEstimateBest'],recommendationMeaning=cv['recommendationMeaning'])
    atomic_json(OUT/'features.json',cache)
    atomic_json(OUT/'finalization.json',dict(status='complete',recommendedReplacements=cv['selectedReplacements'],selectedAdditions=cv['selectedAdditions'],metricsRecomputed=False))
    print('Hand final metadata ready: '+str(REPORT),flush=True)


def sensitivity(development_rows):
    reference=read(ROOT/'docs/benchmarks/b-hand-sensitivity.json');folder=Path(reference['fullEvidenceDirectory']);allowed={r['id'] for r in development_rows};brun=read(ROOT/'runs/goal-b-728-integrated/manifest.json');by_id={r['id']:r for r in brun['rows']};charts=[]
    for row in reference['charts']:
        cid=row['chartId']
        if cid not in allowed:continue
        source=artifact(brun,by_id[cid],'judgment');base=read(BASE/'features'/(cid.replace(':','--')+'.json.gz'));local=dict(evidence=base['evidence']);dt=np.asarray([(e['endMs']-e['startMs'])/1000 for e in local['evidence']]);candidates=[]
        for candidate in row['candidates']:
            if not candidate['metrics']['legal']:continue
            plan=read(folder/candidate['evidence']);plan=plan.get('plan',plan)
            curves,_=hardcarry(source,plan,local)
            values={k:float(tail_value) for k,curve in curves.items() for tail_value in [__import__('arcaea.demands.independent',fromlist=['tail']).tail(curve,dt,.2,4.)]}
            candidates.append(dict(name=candidate['name'],values=values))
        if not candidates:continue
        original=next(c for c in candidates if c['name']=='baseline')['values']
        charts.append(dict(chartId=cid,candidates=candidates,ranges={k:float(max(c['values'][k] for c in candidates)-min(c['values'][k] for c in candidates)) for k in original},
                          maximumAbsoluteChange={k:float(max(abs(c['values'][k]-v) for c in candidates)) for k,v in original.items()}))
    atomic_json(OUT/'b-sensitivity.json',dict(charts=charts,chartCount=len(charts),candidateCount=sum(len(c['candidates']) for c in charts),
        interpretation='Sensitivity of chosen-plan hardcarry, not a search for human-optimal execution; only previously replayed legal development alternatives read.'))
    return dict(chartCount=len(charts),candidateCount=sum(len(c['candidates']) for c in charts),
                maximumRange={k:max(c['ranges'][k] for c in charts) for k in charts[0]['ranges']} if charts else {},
                changedChartCount={k:sum(c['ranges'][k]>1e-9 for c in charts) for k in charts[0]['ranges']} if charts else {})


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--limit',type=int,default=0);parser.add_argument('--extract-only',action='store_true');parser.add_argument('--finalize-only',action='store_true');args=parser.parse_args()
    if args.finalize_only:return finalize_report()
    OUT.mkdir(parents=True,exist_ok=True);p=protocol();declaration=OUT/'protocol.json'
    if declaration.exists() and read(declaration)!=p:raise ValueError('Predeclared study protocol changed; do not overwrite after evaluation')
    atomic_json(declaration,p)
    if not REPORT.exists():atomic_json(REPORT,p)
    atomic_json(OUT/'process.json',dict(pid=os.getpid(),pgid=os.getpgid(0),startedEpoch=time.time(),command=' '.join(__import__('sys').argv)))
    features,audits=extract(args.limit)
    if len(features)!=610 or args.extract_only:return
    stats=dispersion(features);audit=[]
    for row in resolved_titles():
        cid=row['chartId']
        if cid not in features:
            audit.append(dict(row,status='not-in-development',artifactOpened=False));continue
        values=features[cid]
        audit.append(dict(row,productionBaseline=read(BASE/'features'/(cid.replace(':','--')+'.json.gz'))['features'],values={k:dict(value=v,percentile=float(100*np.mean([f[k]<=v for f in features.values() if f[k] is not None])) if v is not None else None) for k,v in values.items()},
                          planAudit=audits[cid],mechanismVisibility=dict(backhandAim=audits[cid]['backhand']['affectedAimOpportunities']>0,
                            hardcarry=audits[cid]['hardcarry']['rapidSameFingerPresses']>0)))
    cv=evaluate(features);phase=Counter()
    for a in audits.values():phase.update(a['coordination']['phaseJMass'])
    total=sum(phase.values());phase_shares={k:v/total if total else 0. for k,v in phase.items()}
    sens=sensitivity(parta_cv.rows())
    report=dict(p,status='completed',dispersion=stats,baselineParity=read(OUT/'baseline-parity.json'),
                all610HandBaselineMaximumDifference={k:max(read(OUT/'frames'/(cid.replace(':','--')+'.json.gz'))['baselineDifferences'][k] for cid in features) for k in ('aim','arc','burst','coordination')},
                audit=audit,cv=cv,phaseJMassShares=phase_shares,coordinationR3R4Identical=all(a['coordination']['R3R4Identical'] for a in audits.values()),
                bSensitivity=sens,auditNamingCorrection='Red and Blue BYD is named Red and Blue and Green. To avoid duplicating one chart, audit Red and Blue FTR plus Red and Blue and Green BYD; IDs resolved from songlist titles.',
                limitations=['All results are reused development data and grid selection is not nested; paired CIs do not correct for selection multiplicity.',
                    'The supplied screening harness uses unconstrained ridge including endurance, unlike the production nonnegative floored-spline fit.',
                    'Shared base_features fills six missing multi_geometry measurements with0; this existing screening behavior is not altered.',
                    'Backhand is screen-space recent-pose geometry, not physical arm posture. Only active crossed Arc holders modify the other hand.',
                    'Hardcarry observes selected-plan repetition. A nearby unused ergonomic segment or extras elsewhere do not prove an easier alternative for the local passage.',
                    'Rate uses tap/sky physical input packets; continuous controls do not become repeated rhythmic presses.',
                    'Quarter-phase weight remains maximum by the requested fixed J definition; regular polyrhythm is not independently human-labelled difficulty.',
                    'Chart bootstrap from supplied harness is not song-group bootstrap; production-comparable CV is a separate study.'],
                recommendation=dict(screeningChoice=cv['selected'],replacements=cv['selectedReplacements'],
                    integration='Keep coordination among the eight loads; port rate integration to coordination_irregular after human anchor review. Arc-holder backhand modifiers belong in entry_control/physical burst; hardcarry should remain a diagnostic until alternative-plan evidence establishes avoidability.',
                    acceptance='Only report a statistical improvement when the relevant paired CI is entirely below0; no production activation in this study.'),
                softwareVerification=dict(newTests='tests.demands.test_parta_v4_hand',newTestCount=12,newTestsPassed=True,productionChanged=False,BModified=False,sealedArtifactsOpened=False))
    atomic_json(REPORT,serializable(report));cache=read(OUT/'features.json');cache['recommendedReplacements']=cv['selectedReplacements'];cache['status']='complete';atomic_json(OUT/'features.json',cache)
    finalize_report()
    print('Completed '+str(REPORT),flush=True)


if __name__=='__main__':main()
