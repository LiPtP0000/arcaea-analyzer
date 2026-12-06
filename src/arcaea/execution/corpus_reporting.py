from arcaea.execution.signoff_audit import native_signoff_complete
"""Parallel AFF-only B validation. Historical contacts never enter generation."""
import argparse
import bisect
import copy
import faulthandler
from collections import Counter
from datetime import datetime, timezone
import gzip
import os
import math
import multiprocessing
from pathlib import Path
from unittest.mock import Mock
import time
import resource
import signal
from arcaea.common.paths import ROOT
from arcaea.common import json_codec as json
from arcaea.common.runtime import atomic_json, guard_resources
from arcaea.execution.representative_survey import normal_motion_audit as _raw_motion_audit, point_at
from arcaea.execution.event_identity import event_rows, rule_events
from arcaea.app.pipeline import native as _native, configuration, rule_definitions




from arcaea.execution.signoff_audit import normal_motion_audit, refinement_shape_audit, is_clean, ta_clear, ta_refinement_progress, motion_clear, repair_peak_admissible, partial_hand_repair_progress, nominal_repair_progress

def runtime_diagnostics(plan, wall, cpu, maximum_seconds=28, repair_seconds=12, native_repair_seconds=None):
    stages = plan.get('stageSeconds',plan.get('generation', {}).get('stageSeconds', {})) or {}
    reasons = []
    if any('timed out' in str(entry.get('error','')).lower() or 'timeout' in str(entry.get('error','')).lower()
           for entry in plan.get('generation', {}).get('freshRepairAudit', [])) and 'externalRepair' not in reasons:
        reasons.append('externalRepair')
    if any('timed out' in str(entry.get('error','')).lower() or 'timeout' in str(entry.get('error','')).lower()
           for entry in plan.get('generation', {}).get('freshRefinementAudit', [])):
        reasons.append('externalRefinement')
    if plan.get('trajectoryRefinement', {}).get('status') == 'watchdog-interrupted':
        reasons.append('trajectoryRefinement.watchdog-interrupted')
    ratio = round(wall / cpu, 3) if cpu > .001 else None
    ta = (plan.get('executionQualityMeasurements') or {}).get('touchAreaStability') or {}
    return dict(seconds=round(wall, 3), cpuSeconds=round(cpu, 3), wallToCpuRatio=ratio,
                wallClockTruncated=bool(reasons), wallClockTruncationReasons=reasons,
                workBudgetExhausted=bool(plan.get("workBudget",{}).get("optionalWorkExhausted") or any(r.get("repairWorkExhausted",False) for r in plan.get("generation",{}).get("freshRepairAudit",[])) or plan.get("search",{}).get("generationCompleted") is False or plan.get("trajectoryRefinement",{}).get("status") in ("work-budget-exhausted","budget-exhausted")),
                schedulerContention=bool(reasons and ratio is not None and ratio >= 2),
                minTouchAreaStability=ta.get('minimumStability', ta.get('minTouchAreaStability')),
                taBelowThresholdCount=ta.get('belowThresholdCount', ta.get('taBelowThresholdCount')))


def failed(row):
    return 'error' in row or not row.get('softwareAccepted', False)



def motion_snapshot(stage,plan):
    r=plan.get('report',{});m=plan.get('executionQualityMeasurements',{}).get('motionReview',{})
    return dict(stage=stage,redLineClear=is_clean(plan),coverage=r.get('coverage'),
        issues=dict(Counter(x['rule'] for x in r.get('issues',[]))),
        e007Subtypes=dict(Counter(x.get('subtype','unspecified') for x in r.get('issues',[]) if x['rule']=='E007')),
        ambiguities=len(r.get('timelineAudit',{}).get('ambiguities',[])),yellowLineClear=motion_clear(plan),
        yellowRegions=m.get('yellowRegionCount'),yellowKinds=dict(Counter(x['kind'] for x in m.get('yellowEvents',[]))),
        peakSpeed=m.get('route',{}).get('peakSpeed'),motionDemand=m.get('route',{}).get('motionDemand'),
        yellowSeverity=max((m.get(k,0) for k in ('peakSpeedRatio','maximumDisplacementRatio','maximumReversalRatio')),default=0))


def summarize(cid,plan,seconds):
    r=plan.get('report',{});p=plan.get('fingerPolicy',{})
    m=plan.get('executionQualityMeasurements',{}).get('motionReview',{})
    s=plan.get('search',{});t=plan.get('trajectoryRefinement',{})
    complete=s.get('generationCompleted',False)
    refined=t.get('completed',False) and t.get('status') in ('early-accept','refined','unchanged','refined-budget-exhausted','budget-exhausted')
    stages=plan.get('generation',{}).get('motionStages',[])
    stage_seconds=plan.get('stageSeconds',plan.get('generation',{}).get('stageSeconds'))
    signed=plan.get('signoff',{})
    views=signed.get('views',{})
    return dict(id=cid,via='fresh-aff-solve',redLineClear=is_clean(plan),yellowLineClear=motion_clear(plan),yellowRegions=m.get('yellowRegionCount'),yellowKinds=dict(Counter(x['kind'] for x in m.get('yellowEvents',[]))),motionStages=stages,nativeInitialDraft=plan.get('nativeInitialDraft'),stageSeconds=stage_seconds,e007Subtypes=dict(Counter(x.get('subtype','unspecified') for x in r.get('issues',[]) if x['rule']=='E007')),valid=is_clean(plan),generationCompleted=complete,initialSearchCompleted=complete,
        jointPlannerAccepted=plan.get('jointPlannerAudit',{}).get('acceptedActions',0),legacyOperatorHits=plan.get('legacyOperatorHits',{}),
        issues=len(r.get('issues',[])),ambiguities=len(r.get('timelineAudit',{}).get('ambiguities',[])),
        accepted=p.get('accepted'),scope=p.get('fingerScopeSupported'),coverage=r.get('coverage'),risks=r.get('counts',{}).get('risk'),
        rules=dict(Counter(x['rule'] for x in r.get('issues',[]))),motionStatus=m.get('status','not-measured'),
        shortWideTransitions=m.get('shortWideTransitions'),microWideTransitions=m.get('microWideTransitions'),routeMotion=m.get('route'),refinementStatus=t.get('status'),
        refinementCompleted=t.get('completed',False),freshReplayCovered=is_clean(plan),
        softwareAccepted=native_signoff_complete(signed),signoffProtocol=signed.get('protocol'),
        originalPassed=views.get('original',{}).get('passed'),mirrorPassed=views.get('mirror',{}).get('passed'),
        robustnessDiagnostics=signed.get('robustnessDiagnostics',{}),
        humanFeasibilityCertified=False,seconds=round(seconds,3))


def plan_telemetry(plan):
    report = plan.get('report') or {}
    policy = plan.get('fingerPolicy') or {}
    refine = plan.get('trajectoryRefinement') or {}
    certs = policy.get('certificates') or []
    ambiguity = report.get('timelineAudit', {}).get('ambiguities') or []
    return dict(ambiguityKinds=dict(Counter(x.get('kind', 'unspecified') for x in ambiguity)),
                ecoRounds=refine.get('ecoRoundsTriggered', 0),
                ecoApplied=len(refine.get('appliedEcoMoves') or []),
                peakSimultaneousContacts=report.get('physicalContactPeak'),
                certCount=len(certs),
                necessaryCertCount=sum(c.get('necessary') is True or c.get('basis') == 'necessary' for c in certs),
                appliedCertCount=len(policy.get('appliedCertificates') or []),
                fingerScopeSupported=policy.get('fingerScopeSupported'),
                sameHandGeometryCompliant=policy.get('sameHandGeometryCompliant'),
                e001Track0Count=sum(e.get('rule') == 'E001' and e.get('track') == 0 for e in report.get('issues', [])))


def root_cause_bucket(row):
    """Exclusive engineering triage, ordered by evidence rather than chart names."""
    if row.get('error') or row.get('chartHardTimeout'):
        return 'error-or-timeout'
    if row.get('softwareAccepted'):
        return 'pass'
    rules = row.get('rules', row.get('issues', {}))
    rules = rules if isinstance(rules, dict) else {}
    if row.get('redLineClear'):
        if row.get('refinementStatus') == 'watchdog-interrupted':
            return 'yellow-only-refine-watchdog'
        if row.get('ecoRounds', 0) and not row.get('ecoApplied', 0):
            return 'yellow-only-eco-unapplied'
        return 'yellow-only-other' if not row.get('yellowLineClear') else 'acceptance-incomplete'
    kinds = row.get('ambiguityKinds') or {}
    if not sum(rules.values()) and row.get('ambiguities', 0) and kinds and all('dye' in k.lower() or k in ('simultaneous-color-priority', 'simultaneous-touch-priority') for k in kinds):
        return 'dye-ambiguity-only'
    multi = ((row.get('peakSimultaneousContacts') or 0) > 2 or
             (row.get('appliedCertCount') or 0) > 0)
    if multi and rules.get('E001'):
        if row.get('sameHandGeometryCompliant') is False:
            return 'multifinger-ergonomic-e001'
        # Track-0 classification requires a track witness, not merely a high peak.
        if row.get('e001Track0Count', 0):
            return 'multifinger-track0-e001'
        return 'multifinger-other-e001'
    if not multi and (rules.get('E006') or rules.get('E007')):
        return 'two-index-e006-e007-cascade'
    if not multi and rules.get('E001'):
        return 'two-index-e001-residual'
    return 'other-red-failure'


def chart_record(row):
    """Compact records have rule counts; legacy summary rows keep numeric issues."""
    rules = row.get('rules', row.get('issues', {}))
    rules = rules if isinstance(rules, dict) else {}
    result = dict(id=row['id'], seconds=row.get('seconds'), cpuSeconds=row.get('cpuSeconds'),
        stageSeconds=row.get('stageSeconds') or {},
        recordedWork=row.get('recordedWork') or {},
        redLineClear=row.get('redLineClear', row.get('valid', False)),
        yellowLineClear=row.get('yellowLineClear', False),
        softwareAccepted=row.get('softwareAccepted', False), issues=rules,
        signoffProtocol=row.get('signoffProtocol'),originalPassed=row.get('originalPassed'),mirrorPassed=row.get('mirrorPassed'),
        robustnessDiagnostics=row.get('robustnessDiagnostics') or {},
        issueTotal=row.get('issueTotal', row.get('issues') if isinstance(row.get('issues'), int) else sum(rules.values())),
        ambiguities=row.get('ambiguities', 0), ambiguityKinds=row.get('ambiguityKinds') or {},
        yellowRegions=row.get('yellowRegions'), refinementStatus=row.get('refinementStatus'),
        ecoRounds=row.get('ecoRounds', 0), ecoApplied=row.get('ecoApplied', 0),
        peakSimultaneousContacts=row.get('peakSimultaneousContacts'), certCount=row.get('certCount', 0),
        necessaryCertCount=row.get('necessaryCertCount', 0), appliedCertCount=row.get('appliedCertCount', 0),
        fingerScopeSupported=row.get('fingerScopeSupported', row.get('scope')),
        sameHandGeometryCompliant=row.get('sameHandGeometryCompliant'),
        minTouchAreaStability=row.get('minTouchAreaStability'),
        wallClockTruncationReasons=row.get('wallClockTruncationReasons') or [],
        error=row.get('error'), chartHardTimeout=row.get('chartHardTimeout', False),
        e001Track0Count=row.get('e001Track0Count', 0), humanFeasibilityCertified=False)
    result['rootCauseBucket'] = root_cause_bucket(result)
    return result


def aggregate_records(records):
    def number(value):
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) and value >= 0
    measured = [r for r in records if number(r.get('seconds'))]
    eligible = [r for r in measured if not (r.get('error') or r.get('chartHardTimeout') or r.get('wallClockTruncationReasons')
                                          or r.get('refinementStatus') == 'watchdog-interrupted')]
    values = sorted(float(r['seconds']) for r in measured)
    def percentile(values, fraction):
        if not values:
            return None
        position = (len(values) - 1) * fraction
        lo = int(position); hi = min(lo + 1, len(values) - 1)
        return round(values[lo] + (values[hi] - values[lo]) * (position - lo), 6)
    slow = sorted(measured,
                  key=lambda r: (-r['seconds'], r['id']))[:20]
    keys = ('id', 'seconds', 'stageSeconds', 'redLineClear', 'yellowLineClear', 'softwareAccepted', 'rootCauseBucket')
    latency = dict(p50=percentile(values,.5), p90=percentile(values,.9), p95=percentile(values,.95), p99=percentile(values,.99),
                   max=max(values) if values else None,
                   mean=sum(values)/len(values) if values else None,
                   totalChartSeconds=sum(values),
                   top20Slowest=[{k:r.get(k) for k in keys} for r in slow])
    uncensored_times=sorted(r['seconds'] for r in eligible)
    uncensored_latency=dict(observations=len(uncensored_times),errorOrCensoredExcluded=len(measured)-len(eligible),
                             p50=percentile(uncensored_times,.5),p95=percentile(uncensored_times,.95))
    accepted_times=sorted(r['seconds'] for r in eligible if r.get('softwareAccepted'))
    accepted_latency=dict(observations=len(accepted_times),p50=percentile(accepted_times,.5),p95=percentile(accepted_times,.95))
    stages={}
    for key in ('generation','repair','motionOptimization','signoff'):
        sample=sorted(r['stageSeconds'][key] for r in eligible if number((r.get('stageSeconds') or {}).get(key)))
        stages[key]=dict(observations=len(sample),p50=percentile(sample,.5),p95=percentile(sample,.95),
                         totalSeconds=sum(sample) if sample else None)
    work={}
    for key in ('probeChecks','replayChecks','checkpoints'):
        sample=[r['recordedWork'][key] for r in records if number(r.get('recordedWork',{}).get(key))]
        work[key]=dict(observations=len(sample),total=sum(sample) if sample else None)
    timeouts=dict(refineWatchdog=0,externalRepair=0,nativeSolve=0,chartHardTimeout=0)
    watchdogs=dict(any=0,externalRefinement=0,dualNominalSignoff=0)
    buckets = {}
    for row in sorted(records, key=lambda r:r['id']):
        reasons = row.get('wallClockTruncationReasons') or []
        refine_watchdog=row.get('refinementStatus') == 'watchdog-interrupted' or 'trajectoryRefinement.watchdog-interrupted' in reasons
        timeouts['refineWatchdog'] += int(refine_watchdog)
        watchdogs['any'] += int(bool(reasons) or row.get('chartHardTimeout',False) or refine_watchdog)
        for key in ('externalRefinement','dualNominalSignoff'):
            watchdogs[key]+=int(key in reasons)
        for key in ('externalRepair','nativeSolve','chartHardTimeout'):
            timeouts[key] += int(bool(row.get(key)) if key == 'chartHardTimeout' else key in reasons)
        bucket = buckets.setdefault(root_cause_bucket(row), dict(count=0, representativeChartIds=[]))
        bucket['count'] += 1
        if len(bucket['representativeChartIds']) < 5:
            bucket['representativeChartIds'].append(row['id'])
    return dict(latencyStats=latency,uncensoredLatencyStats=uncensored_latency,acceptedLatencyStats=accepted_latency,
                stageLatencyStats=stages,recordedWork=work,timeoutCounts=timeouts,watchdogCounts=watchdogs,
                rootCauseBuckets=dict(sorted(buckets.items())))


def write_records(path, rows):
    temporary = path.with_name(path.name + f'.tmp.{os.getpid()}')
    try:
        with temporary.open('w') as stream:
            for row in sorted(rows, key=lambda r:r['id']):
                stream.write(json.dumps(chart_record(row), sort_keys=True) + '\n')
            stream.flush(); os.fsync(stream.fileno())
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)



def legacy_operator_telemetry(rows):
    totals={}
    for chart in rows:
        for name,entry in chart.get('legacyOperatorHits',{}).items():
            total=totals.setdefault(name,dict(totalAttempts=0,totalHits=0,totalSeconds=0.,hitCharts=set()))
            total['totalAttempts']+=entry.get('attempts',0)
            total['totalHits']+=entry.get('hits',0)
            total['totalSeconds']+=entry.get('seconds',0.)
            if entry.get('hits',0)>0:total['hitCharts'].add(chart['id'])
    return {name:dict(total, totalSeconds=round(total['totalSeconds'],3),hitCharts=sorted(total['hitCharts']))
            for name,total in sorted(totals.items())}


