"""Portable, independently replayed B evidence for downstream consumers.

Exporting evidence does not accept B, train A, or replace feature/model data.
"""
from collections import Counter
from contextlib import contextmanager
import gzip
import os
from pathlib import Path
import shutil
import signal
import sqlite3
import time
from arcaea.app.pipeline import configuration,native
from arcaea.common import json_codec as json
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.execution.explain import explain


@contextmanager
def profile_at(path):
    previous=os.environ.get('ANALYZER_CONFIG');os.environ['ANALYZER_CONFIG']=str(path)
    try:yield
    finally:
        if previous is None:os.environ.pop('ANALYZER_CONFIG',None)
        else:os.environ['ANALYZER_CONFIG']=previous


def compressed(path,value):
    with gzip.open(path,'wb') as stream:stream.write(json.dumps(value,allow_nan=False).encode())


def export_run(directory,output,*,solver_snapshot=None,max_seconds=1800,timeout=60):
    guard_resources();directory=Path(directory).resolve();output=Path(output).resolve()
    manifest=json.loads((directory/'manifest.json').read_bytes());inputs=manifest['configuration']['inputs']
    saved={r['id']:r for r in manifest['rows']};rules=manifest['configuration']['rules']
    output.mkdir(parents=True,exist_ok=False);(output/'rules').mkdir();(output/'charts').mkdir()
    for name,deck in rules.items():atomic_json(output/'rules'/name,deck)
    config=dict(configuration());snapshot=Path(solver_snapshot).resolve() if solver_snapshot else None
    binary=snapshot/'analyzer-engine' if snapshot else ROOT/config['engine']
    shutil.copy2(binary,output/'analyzer-engine')
    if snapshot and (snapshot/'source.tar.gz').is_file():shutil.copy2(snapshot/'source.tar.gz',output/'source.tar.gz')
    config.update(engine=str(output/'analyzer-engine'),rules=str(output/'rules'),data=str(output/'unused-artifact-index'))
    atomic_json(output/'profile.json',config);atomic_json(output/'input-manifest.json',manifest)
    shutil.copy2(Path(__file__).with_name('replay_snapshot.py'),output/'replay.py')
    db=sqlite3.connect((Path(manifest['dataDirectory'])/'index.sqlite3').as_uri()+'?mode=ro',uri=True)
    start=time.monotonic();deadline=start+max_seconds;rows=[];state='running'
    def save():
        atomic_json(output/'manifest.json',dict(format='b-execution-interface/1',inputFormat=manifest['format'],
            inputSemantics=manifest['configuration'].get('semantics'),judgmentFormat='judgment-set/2',executionFormat='execution-plan/2',
            rawExecutionMeasurementFormat='execution-measurements/2',ergonomicsFormat='execution-ergonomics/1',
            sourceRun=str(directory),solverSnapshot=str(snapshot) if snapshot else None,
            provenance='Original AFF and native Source/common-timeline replay; automatic execution candidates',
            state=state,total=len(inputs),visited=len(rows),completed=sum(r['status']!='pending' for r in rows),pending=len(inputs)-sum(r['status']!='pending' for r in rows),
            pendingIds=[r['id'] for r in rows if r['status']=='pending']+[x['id'] for x in inputs[len(rows):]],rows=rows,counts=dict(Counter(r['status'] for r in rows)),
            seconds=time.monotonic()-start,workerTimeoutSeconds=timeout,computeBudgetSeconds=max_seconds,
            bAcceptance='not-accepted',aIntegration='not-started-awaiting-B-acceptance',
            rawDemandRecomputation='not-run-awaiting-B-acceptance',modelSelectionChanged=False,
            referenceStatus='separate-reference-report-required',
            dataPolicy=dict(officialConstants=False,communityConstants=False,referenceHandInput=False,learnedPolicy=False)))
    def artifact(key):
        found=db.execute('SELECT path FROM artifacts WHERE key=?',(key,)).fetchone()
        if not found:raise ValueError('Execution artifact is not indexed')
        with gzip.open(found[0],'rb') as stream:body=stream.read(128*1024**2+1)
        if len(body)>128*1024**2:raise ValueError('Artifact exceeds 128MiB export bound')
        return json.loads(body)
    def call(command,path,**kwargs):
        remaining=deadline-time.monotonic()-5
        if remaining<1:raise ValueError('Export compute budget exhausted before worker start')
        return native(command,path,work=output/'workers',timeout=min(timeout,remaining),**kwargs)
    save()
    try:
        with profile_at(output/'profile.json'):
            for i,item in enumerate(inputs):
                if deadline-time.monotonic()<timeout+5:state='budget-stopped';break
                guard_resources();row=dict(id=item['id'],status='pending',sourcePath=item['path'])
                old=saved.get(item['id'])
                if old is None or not old.get('artifacts',{}).get('execution'):
                    row.update(status=old['status'] if old else 'pending',reason=old.get('error','No execution artifact') if old else 'Input was not processed')
                    rows.append(row);save();continue
                folder=output/'charts'/f'{i+1:04}';folder.mkdir()
                try:
                    shutil.copy2(item['path'],folder/'chart.aff');seed=artifact(old['artifacts']['execution'])
                    source=call('judgment',folder/'chart.aff');plan=call('check',folder/'chart.aff',plan=seed)
                    if plan['contacts']!=seed['contacts']:raise ValueError('Export replay changed actual input contacts')
                    expected={j['id'] for j in source['judgments']};hits=[h['judgment'] for h in plan['report']['judgmentHits']]
                    if len(hits)!=len(set(hits)) or not set(hits)<=expected or plan['measurements']['sourceJudgments']!=len(expected) or plan['measurements']['scoreCount']!=source['scoreCount']:raise ValueError('Fresh input/score ledger mismatch')
                    explanation=explain(source,plan,plan['report'],rules['techniques.json']);r=plan['report'];policy=plan['fingerPolicy']
                    quality=dict(format='execution-quality/1',sourceIssues=source['issues'],
                        inputCoverage=explanation['ledger'],judgmentCoverage=r['coverage'],
                        scoringLedger=explanation['scoringLedger'],physicalInputLedger=explanation['physicalInputLedger'],
                        executionStatus=r['status'],executionErrors=r['issues'],precisionRisks=r['warnings'],
                        dyeAmbiguities=r['timelineAudit']['ambiguities'],physicalContactPeak=r['physicalContactPeak'],
                        handPolicy=policy['status'],fingerScopeSupported=policy['fingerScopeSupported'],
                        registeredRequirementScope=policy.get('registeredRequirementScope'),sourceDemandRetention=plan.get('sourceDemandRetention'),
                        necessityCertificates=policy['certificates'],actualExtraEpisodes=policy['extraEpisodes'],
                        explanationStatus=explanation['explanationStatus'],unresolvedMotifs=explanation['unresolvedMotifs'],
                        mechanismUncertainty=explanation['mechanismUncertainty'],referenceStatus='not-evaluated-in-export',
                        replay=dict(freshNativeSource=True,freshNativePlan=True,sourceRunArtifact=old['artifacts']['execution']),
                        bAcceptance='not-accepted',aIntegration='not-started')
                    compressed(folder/'JudgmentSet.json.gz',source);compressed(folder/'ExecutionPlan.json.gz',plan)
                    compressed(folder/'RawExecutionMeasurements.json.gz',plan['measurements']);compressed(folder/'Explanation.json.gz',explanation)
                    compressed(folder/'SegmentQuality.json.gz',dict(format='execution-segment-quality/1',sources=explanation['sourceSegments'],comparisons=explanation['comparisonSegments'],controls=explanation['controls'],transitions=explanation['transitions'],commonTimeline='ExecutionPlan.report.timelineAudit',wholeChartAcceptance=False))
                    atomic_json(folder/'Quality.json',quality)
                    complete=r['status']=='valid' and policy['accepted'] and explanation['explanationStatus']=='trace-complete' and not quality['dyeAmbiguities']
                    unsupported_family=policy.get('registeredRequirementScope',{}).get('outsideSupportedProfile',False)
                    row.update(status='unsupported' if source['issues'] or unsupported_family else 'trace-complete' if complete else 'unresolved',
                        directory=str(folder.relative_to(output)),executionStatus=r['status'],handPolicy=policy['status'],
                        registeredFamilyOutsideProfile=unsupported_family,physicalPlanScopeSupported=policy['fingerScopeSupported'],
                        explanationStatus=explanation['explanationStatus'],missingJudgments=len(expected-set(hits)),
                        errors=r['counts']['error'],risks=r['counts']['risk'],dyeAmbiguities=len(quality['dyeAmbiguities']),
                        sourceJudgments=len(expected),scoreCount=source['scoreCount'],referenceStatus='separate-report-required')
                except (ValueError,OSError,KeyError) as error:row.update(status='error',error=str(error),directory=str(folder.relative_to(output)))
                rows.append(row);save()
            else:state='complete'
    except BaseException:state='interrupted';save();raise
    finally:db.close();save()
    return json.loads((output/'manifest.json').read_bytes())


def main(args):
    def stop(signum,frame):raise KeyboardInterrupt('Owned B export interrupted '+str(signum))
    previous={s:signal.signal(s,stop) for s in (signal.SIGINT,signal.SIGTERM)}
    try:value=export_run(args.run,args.output,solver_snapshot=args.solver_snapshot,max_seconds=args.max_seconds,timeout=args.timeout)
    finally:
        for s,handler in previous.items():signal.signal(s,handler)
    print(json.dumps({k:value[k] for k in ('format','state','total','completed','pending','counts','bAcceptance','aIntegration')},indent=2))
    return 0 if value['state']=='complete' and not value['counts'].get('error') else 2
