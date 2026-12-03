"""Trace actual execution roles; necessity and game legality stay separate.

This module consumes an independently replayed ledger. It does not search hands,
fit labels, or infer physical fingers from a video color channel.
"""
from bisect import bisect_left,bisect_right
from collections import Counter,defaultdict
import math
from arcaea.execution.selection import physical_input_consumptions


def explain(source,plan,report,definition):
    spec=definition['taxonomy'];objects={o['id']:o for o in source['objects']}
    contacts={c['id']:c for c in plan['contacts']}
    by_contact=defaultdict(list)
    for hit in report['judgmentHits']:by_contact[hit['contact']].append(hit)
    physical_consumptions,physical_method=physical_input_consumptions(source,report)
    physical_by_source=defaultdict(list)
    for event in physical_consumptions:physical_by_source[event['source']].append(event)
    first_judgment={}
    for tick in source['judgments']:first_judgment.setdefault(tick['source'],tick['id'])
    paths={key:([k['timeMs'] for k in c['path']],[k['point'] for k in c['path']]) for key,c in contacts.items()}
    def position(key,t):
        times,points=paths[key];i=max(0,min(len(times)-2,bisect_right(times,t)-1))
        if len(times)==1:return points[0]
        r=max(0,min(1,(t-times[i])/max(1e-12,times[i+1]-times[i])))
        return [points[i][k]+r*(points[i+1][k]-points[i][k]) for k in (0,1)]
    events=[]
    for hit in physical_consumptions:
        o=objects[hit['source']]
        if o['kind'] not in ('tap','sky'):continue
        if hit.get('contact') not in contacts or hit.get('timeMs') is None:continue
        c=contacts[hit['contact']];events.append(dict(id=hit.get('judgment',first_judgment[o['id']]),source=o['id'],kind=o['kind'],nominalMs=o['timeMs'],
            timeMs=hit['timeMs'],contact=c['id'],finger=c['finger'],hand=c['finger'][0],target=o['point'],
            point=position(c['id'],hit['timeMs']),entryMs=c['startMs'],releaseMs=c['endMs'],targetJudgmentHit=hit['targetJudgmentHit']))
    events.sort(key=lambda e:(e['timeMs'],e['source']))
    # These certificates use the registered no-roll packet rule, not difficulty.
    # More general continuous/chord certificates remain explicit unresolved work.
    discrete=sorted((o for o in source['objects'] if o['kind'] in ('tap','sky')),key=lambda o:(o['timeMs'],o['id']))
    certificates=[];covered_packets=set()
    for i,o in enumerate(discrete):
        packet=[]
        for other in discrete[i:]:
            if other['timeMs']>o['timeMs']+spec['packetMs']:break
            packet.append(other)
        ids=frozenset(p['id'] for p in packet)
        if len(packet)<3 or ids in covered_packets:continue
        if any(ids<frozenset(c['sources']) for c in certificates):continue
        certificates=[c for c in certificates if not frozenset(c['sources'])<ids];covered_packets.add(ids)
        certificates.append(dict(id='down-packet-'+str(i),kind='distinct-down-no-roll',
            scope='registered-technique-family',sources=sorted(ids),startMs=o['timeMs'],endMs=packet[-1]['timeMs'],
            minimumDistinctFingers=len(packet),extraBeyondTwo=len(packet)-2,
            argument='Each down consumes one discrete source; the registered packet rule forbids reusing a physical finger inside this simultaneous packet.'))
    blocks=[]
    for key,c in contacts.items():
        controlled=sorted({h['source'] for h in by_contact[key] if objects[h['source']]['kind'] in ('arc','hold')})
        if not controlled:continue
        blocks.append(dict(id='control-'+key,kind='continuous-control',contact=key,hand=c['finger'][0],finger=c['finger'],
            sources=controlled,startMs=c['startMs'],endMs=c['endMs'],pathReference=key,
            judgments=[h['judgment'] for h in by_contact[key] if h['source'] in controlled]))
    motifs=[]
    def add(kind,run,**extra):
        motifs.append(dict(id='technique-'+str(len(motifs)),kind=kind,startMs=run[0]['timeMs'],endMs=run[-1]['timeMs'],
            sources=[e['source'] for e in run],events=[e['id'] for e in run],hands=[e['hand'] for e in run],
            fingers=[e['finger'] for e in run],contacts=list(dict.fromkeys(e['contact'] for e in run)),**extra))
    singles=[];nominal_times=sorted(e['nominalMs'] for e in events)
    for e in events:
        simultaneous=bisect_right(nominal_times,e['nominalMs']+spec['packetMs'])-bisect_left(nominal_times,e['nominalMs']-spec['packetMs'])
        if simultaneous==1:singles.append(e)
        else:singles.append(None)
    # Complete comparison spans are independent of presentation chunk length.
    # They describe selected hands and never establish unavoidable repetition.
    comparison_segments=[]
    for mode in ('alternate','repeat'):
        complete_run=[]
        def whole():
            minimum=spec['minimumAlternationDowns'] if mode=='alternate' else spec['minimumRepetitionDowns']
            if len(complete_run)<minimum:return
            ids={e['source'] for e in complete_run};lo=min(e['nominalMs'] for e in complete_run);hi=max(e['nominalMs'] for e in complete_run)
            expected={o['id'] for o in discrete if lo<=o['timeMs']<=hi};missing=sorted(expected-ids)
            comparison_segments.append(dict(id='comparison-'+str(len(comparison_segments)),mode=mode,
                startMs=complete_run[0]['timeMs'],endMs=complete_run[-1]['timeMs'],nominalSpanMs=[lo,hi],
                events=[e['id'] for e in complete_run],sources=[e['source'] for e in complete_run],
                hands=[e['hand'] for e in complete_run],contacts=list(dict.fromkeys(e['contact'] for e in complete_run)),
                missingDiscreteSources=missing,completeDiscreteSpan=not missing,
                evidence='Descriptive whole selected run; necessity requires independent complete-span evidence'))
        for e in [*singles,None]:
            relation=not complete_run or e is not None and (e['hand']!=complete_run[-1]['hand'] if mode=='alternate' else e['hand']==complete_run[-1]['hand'])
            close=not complete_run or e is not None and 0<e['timeMs']-complete_run[-1]['timeMs']<=spec['runBreakMs']
            if e is None or not relation or not close:whole();complete_run=[]
            if e is not None:complete_run.append(e)
    for mode in ('alternate','repeat'):
        run=[]
        def flush():
            if len(run)<(spec['minimumAlternationDowns'] if mode=='alternate' else spec['minimumRepetitionDowns']):return
            stationary=all(e['kind']==run[0]['kind'] and math.dist(e['target'],run[0]['target'])<=spec['stationaryTargetTolerance'] for e in run)
            layer_alt=all(a['kind']!=b['kind'] for a,b in zip(run,run[1:]))
            if mode=='alternate':
                kind='ground-sky-alternation' if layer_alt else 'alternating-jack' if stationary else 'alternation'
                add(kind,run,layout='repeated-target' if stationary else 'changing-target',necessity='not-applicable')
            else:
                other='R' if run[0]['hand']=='L' else 'L'
                overlapping=[b for b in blocks if b['hand']==other and any(b['startMs']<=e['timeMs']<b['endMs'] for e in run)]
                # Occupation is evidence to investigate, not a necessity proof.
                necessity='unresolved' if overlapping else 'not-forced-by-continuous-occupation'
                add('same-hand-jack' if stationary else 'same-hand-mixed-repetition',run,necessity=necessity,
                    overlappingControls=[b['id'] for b in overlapping],forced=None,
                    missingEvidence=['certified-control-lock-or-common-schedule-obstruction'] if overlapping else [])
        for e in [*singles,None]:
            relation=not run or e is not None and (e['hand']!=run[-1]['hand'] if mode=='alternate' else e['hand']==run[-1]['hand'])
            close=not run or e is not None and 0<e['timeMs']-run[-1]['timeMs']<=spec['runBreakMs'] and e['timeMs']-run[0]['timeMs']<=spec['maximumRunMs']
            if e is None or not relation or not close:
                flush();run=[]
            if e is not None:run.append(e)
    for b in blocks:
        run=[e for e in events if e['hand']!=b['hand'] and b['startMs']<=e['timeMs']<b['endMs']]
        arcs=[objects[s] for s in b['sources'] if objects[s]['kind']=='arc']
        moving=any(o['geometry']['x0']!=o['geometry']['x1'] or o['geometry']['y0']!=o['geometry']['y1'] for o in arcs)
        b['shape']='moving-snake' if moving else 'stationary-snake' if arcs else 'ground-hold'
        b['shapeBasis']='Source geometry; actual input motion is reported separately'
        path=contacts[b['contact']]['path']
        b['actualPathMoves']=any(k['point']!=path[0]['point'] for k in path[1:])
        b['selectedMethod']=b['shape']+'-with-single-inputs' if run else b['shape']
        b['otherHandDiscreteEvents']=[e['id'] for e in run]
        b['necessity']='not-inferred-from-selected-control'
        if run:add('arc-plus-discrete' if any(objects[s]['kind']=='arc' for s in b['sources']) else 'hold-plus-discrete',run,
            control=b['id'],controlSources=b['sources'],selectedMethod=b['selectedMethod'],necessity='not-inferred-from-occupation-alone')
    for motif in motifs:
        if 'forced' not in motif:continue
        span=next((c for c in comparison_segments if c['mode']=='repeat' and set(motif['events'])<=set(c['events'])),None)
        motif['comparisonSegment']=span['id'] if span else None
        motif['coversWholeComparison']=bool(span and span['completeDiscreteSpan'] and motif['events']==span['events'])
    # A conventional selected method can be described without proving it is
    # unavoidable. Keep the whole comparison, including long runs and missing
    # inputs; presentation chunks and selected control presence are not proofs.
    comparison_methods=[]
    event_lookup={e['id']:e for e in events}
    for span in comparison_segments:
        run=[event_lookup[key] for key in span['events']]
        stationary=all(e['kind']==run[0]['kind'] and math.dist(e['target'],run[0]['target'])<=spec['stationaryTargetTolerance'] for e in run)
        layers={e['kind'] for e in run}
        output=('alternating-' if span['mode']=='alternate' else 'single-hand-')+('jack' if stationary else 'ground-sky-stream' if len(layers)>1 else 'ground-stream' if layers=={'tap'} else 'sky-stream')
        controls=[]
        for b in blocks:
            covered=[e['id'] for e in run if b['hand']!=e['hand'] and b['startMs']<=e['timeMs']<b['endMs']]
            if not covered:continue
            controls.append(dict(control=b['id'],contact=b['contact'],finger=b['finger'],sources=b['sources'],
                contactSpanMs=[b['startMs'],b['endMs']],oppositeOutputEvents=covered,
                presentAcrossEveryOutput=len(covered)==len(run),actualControlJudgments=b['judgments'],
                pathReference=b['contact'],meaning='Actual controller episode presence and consumed judgments; not a no-release lock or continuous geometric-coverage proof'))
        comparison_methods.append(dict(comparison=span['id'],outputMethod=output,events=span['events'],sources=span['sources'],
            hands=span['hands'],contacts=span['contacts'],nominalSpanMs=span['nominalSpanMs'],
            completeDiscreteSpan=span['completeDiscreteSpan'],missingDiscreteSources=span['missingDiscreteSources'],
            descriptionStatus='complete-selected-comparison' if span['completeDiscreteSpan'] else 'partial-selected-comparison',
            controlComposition=controls,necessityStatus='separate-evidence-required',referenceStatus='not-evaluated',
            wholeChartAcceptance=False))
    # A source lock is stronger than selected occupation: every allowed
    # contiguous-color execution must keep one episode through its required
    # span. Identify that episode using actual endpoint hits, not declarations.
    policy_evidence=plan.get('fingerPolicy',{})
    hit_contacts={h['judgment']:h['contact'] for h in report['judgmentHits']}
    lock_witnesses=[]
    for lock in policy_evidence.get('controlLocks',[]):
        first=hit_contacts.get(lock['firstJudgment']);last=hit_contacts.get(lock['lastJudgment'])
        if first is None or first!=last:continue
        c=contacts[first];a,b=lock['requiredSpanMs']
        if c['finger'] not in ('L.index','R.index') or c['startMs']>a or c['endMs']<b:continue
        lock_witnesses.append(dict(**lock,contact=first,finger=c['finger'],hand=c['finger'][0]))
    events_by_id={e['id']:e for e in events}
    source_windows={t['id']:t['contactWindows'] for t in source['judgments']}
    for motif in motifs:
        if 'forced' not in motif or not motif.get('overlappingControls'):continue
        run=[events_by_id[key] for key in motif['events']]
        witnesses=[]
        if report['status']=='valid' and policy_evidence.get('status')=='two-index-witness':
            for e in run:
                windows=source_windows[e['id']]
                if not windows:continue
                pure_interval=[min(w[0] for w in windows),max(w[1] for w in windows)]
                proof=next((p for p in lock_witnesses if p['hand']!=e['hand'] and
                    p['requiredSpanMs'][0]<pure_interval[0] and
                    p['requiredSpanMs'][1]>pure_interval[1]),None)
                if proof:witnesses.append(dict(event=e['id'],source=e['source'],lock=proof['id'],
                    lockedContact=proof['contact'],lockedFinger=proof['finger'],
                    pureIntervalMs=pure_interval))
        if len(witnesses)==len(run):
            motif.update(forced=True,necessity='certified-within-two-index-contiguous-color-family',
                forceScope='registered-two-index-contiguous-color-family',forceEvidence=witnesses,missingEvidence=[])
    # Only fresh native verification can turn a recipe into evidence. A whole
    # three-event alternating execution disproves unavoidability of exactly
    # that run; it says nothing about longer or partially overlapping motifs.
    role_alternatives=report.get('roleAlternativeAudit',{}) if spec.get('alternativeEvidence') else {}
    for motif in motifs:
        if motif.get('necessity')!='unresolved' or len(motif['sources'])!=3 or not motif.get('coversWholeComparison'):continue
        proof=next((p for p in role_alternatives.get('accepted',[]) if p['sources']==motif['sources'] and
                    p['beforeHands']==motif['hands'] and p['timingVariantsChecked']==9 and
                    p['sourceJudgments']==len(source['judgments'])),None)
        if proof:
            motif.update(forced=False,necessity='stable-alternating-counterexample',
                forceScope='complete-three-event-run',alternativeEvidence=proof['id'],missingEvidence=[])
    transitions=[]
    grouped=defaultdict(list)
    for c in plan['contacts']:grouped[c['finger']].append(c)
    for finger,episodes in grouped.items():
        episodes.sort(key=lambda c:(c['startMs'],c['endMs']))
        for a,b in zip(episodes,episodes[1:]):
            gap=b['startMs']-a['endMs'];distance=math.dist(a['path'][-1]['point'],b['path'][0]['point'])
            transitions.append(dict(finger=finger,hand=finger[0],fromContact=a['id'],toContact=b['id'],
                releaseMs=a['endMs'],entryMs=b['startMs'],availableMs=gap,distance=distance,
                speed=distance/(gap/1000) if gap>0 else 0 if distance==0 else None,
                commonTimelineValid=gap>=0 and (gap>0 or distance==0)))
    extras=[]
    for key,c in contacts.items():
        if c['finger'] in ('L.index','R.index'):continue
        actual=[e for e in events if e['contact']==key]
        proof=next((p for p in certificates if len(actual)==1 and actual[0]['source'] in p['sources']),None)
        continuous=any(objects[h['source']]['kind'] in ('arc','hold') for h in by_contact[key])
        extras.append(dict(contact=key,finger=c['finger'],sources=[e['source'] for e in actual],
            status='necessary-chord-certified' if proof and not continuous else 'two-index-search-unresolved',
            certificate=proof['id'] if proof and not continuous else None,
            reason='Direct no-roll down-packet lower bound' if proof and not continuous else 'No complete necessity certificate for this extra episode'))
    # A minimum bound does not authorize extra fingers beyond that bound.
    for proof in certificates:
        assigned=[e for e in extras if e['certificate']==proof['id']]
        if len(assigned)>proof['extraBeyondTwo']:
            for e in assigned:e.update(status='two-index-search-unresolved',reason='Additional episodes exceed the certified lower bound; continuing-obligation proof is missing')
    policy='two-index-witness' if not extras and report['status']=='valid' else 'necessary-chord-certified' if report['status']=='valid' and extras and all(e['status']=='necessary-chord-certified' for e in extras) else 'two-index-search-unresolved'
    if any(p['minimumDistinctFingers']>5 for p in certificates):policy='two-index-search-unresolved'
    native_policy=plan.get('fingerPolicy')
    if native_policy:
        policy=native_policy['status'];certificates=native_policy['certificates'];extras=native_policy['extraEpisodes']
    source_ids={t['id'] for t in source['judgments']};actual_ids={h['judgment'] for h in report['judgmentHits']}
    missing=sorted(source_ids-actual_ids);unknown=[m['id'] for m in motifs if m.get('necessity')=='unresolved']
    weights={t['id']:t['scoreWeight'] for t in source['judgments']}
    expected_downs={o['id'] for o in discrete};actual_downs={e['source'] for e in physical_consumptions}&expected_downs
    # Global dye/cooldown verification and reference-role checks are additional
    # B gates. This report never promotes software coverage to B acceptance.
    audit=report.get('timelineAudit')
    dye_status='not-evaluated' if audit is None else 'unresolved-order' if audit.get('ambiguities') else 'conservative-witness'
    handoffs=[]
    source_hits=defaultdict(list)
    for h in report['judgmentHits']:
        if objects[h['source']]['kind'] in ('arc','hold'):source_hits[h['source']].append(h)
    judgments={t['id']:t for t in source['judgments']}
    for key,sequence in source_hits.items():
        sequence.sort(key=lambda h:(h['timeMs'],h['judgment']))
        for a,b in zip(sequence,sequence[1:]):
            if a['contact']==b['contact']:continue
            handoffs.append(dict(source=key,fromContact=a['contact'],toContact=b['contact'],
                fromFinger=contacts[a['contact']]['finger'],toFinger=contacts[b['contact']]['finger'],
                previousHitMs=a['timeMs'],nextHitMs=b['timeMs'],
                previousWindow=judgments[a['judgment']]['contactWindows'],nextWindow=judgments[b['judgment']]['contactWindows'],
                releaseMs=contacts[a['contact']]['endMs'],entryMs=contacts[b['contact']]['startMs']))
    # One source segment exists independently of whether the selected plan hit
    # it. These bookkeeping facts are not a whole-chart technique certificate.
    ticks_by_source=defaultdict(list);all_hits_by_source=defaultdict(list);unknown_by_source=defaultdict(list)
    for tick in source['judgments']:ticks_by_source[tick['source']].append(tick)
    for hit in report['judgmentHits']:all_hits_by_source[hit['source']].append(hit)
    for motif in motifs:
        if motif.get('necessity')=='unresolved':
            for key in set(motif['sources']):unknown_by_source[key].append(motif['id'])
    source_segments=[]
    for key,o in objects.items():
        ticks=ticks_by_source[key];hit_list=all_hits_by_source[key];hit_ids={h['judgment'] for h in hit_list};tick_ids={t['id'] for t in ticks};missing_ids=sorted(tick_ids-hit_ids)
        controller_ids=list(dict.fromkeys(h['contact'] for h in hit_list));references={key,*tick_ids,*controller_ids}
        issues=[i for i in report['issues'] if references.intersection(i.get('sources',[]))]
        risks=[w for w in report['warnings'] if w.get('source')==key or w.get('judgment') in tick_ids]
        applicable_extras=[e for e in extras if key in e['sources']]
        extra_evidence=[dict(contact=e['contact'],status=e['status'],certificates=e.get('certificates',[]),
            incidentalContinuousHit=key in e.get('incidentalContinuousSources',[]),
            admittedRequiredSource=key in e.get('admissionSources',[])) for e in applicable_extras]
        expected_score=sum(t['scoreWeight'] for t in ticks);actual_score=sum(weights[k] for k in hit_ids)
        windows=[w for t in ticks for w in t['contactWindows']]
        status='auxiliary-geometry' if o['auxiliary'] else ('unresolved-input' if o['kind'] in ('tap','sky') and key not in actual_downs else 'unresolved-judgment') if missing_ids else 'unresolved-technique' if unknown_by_source[key] else 'unresolved-necessity' if any(e['status'] not in ('necessary-chord-certified','optional-technique-certified') for e in applicable_extras) else 'traceable-source-consumption'
        source_segments.append(dict(format='execution-source-quality/1',source=key,kind=o['kind'],auxiliary=o['auxiliary'],
            nominalSpanMs=[o['timeMs'],o['endMs']],availableWindowSpanMs=[min(w[0] for w in windows),max(w[1] for w in windows)] if windows else None,
            judgments=[t['id'] for t in ticks],actualHits=hit_list,missingJudgments=missing_ids,
            physicalDiscreteInputExpected=o['kind'] in ('tap','sky'),physicalDiscreteInputConsumed=key in actual_downs,
            actualPhysicalConsumptions=physical_by_source[key],
            physicalControllers=[dict(contact=p['contact'],finger=contacts[p['contact']]['finger'],pathReference=p['contact']) for p in physical_by_source[key] if p.get('contact') in contacts],
            expectedScoreWeight=expected_score,replayedScoreWeight=actual_score,scoringCoverage=actual_score/expected_score if expected_score else None,
            controllers=[dict(contact=c,finger=contacts[c]['finger'],pathReference=c) for c in controller_ids],
            executionIssues=issues,precisionRisks=risks,extraEpisodeEvidence=extra_evidence,unresolvedMotifs=unknown_by_source[key],
            explanationStatus=status,necessityScope='Actual registered episode only; incidental hits do not certify source-wide extra-finger necessity',
            commonTimelineRequired=True,wholeChartAcceptance=False))
    return dict(format='execution-explanation/1',method=spec['method'],judgmentSemantics=source['semantics'],
        timeOriginMs=source.get('timeOriginMs',0),timeConvention='AFF time = report time + timeOriginMs',
        executionSemantics=plan.get('semantics'),inputProfile=plan.get('inputProfile'),legalityStatus=report['status'],handPolicy=policy,handoffs=handoffs,
        roleOptimization=plan.get('roleOptimization'),
        trajectoryRefinement=plan.get('trajectoryRefinement'),sourceDemandRetention=plan.get('sourceDemandRetention'),
        registeredRequirementScope=(native_policy or {}).get('registeredRequirementScope'),
        handoffOptimization=plan.get('handoffOptimization'),
        entryOptimization=plan.get('entryOptimization'),
        pathLegalization=plan.get('pathLegalization'),
        phaseOptimization=plan.get('phaseOptimization'),
        roleAlternatives=role_alternatives,
        routeWindowOptimization=plan.get('routeWindowOptimization'),
        policyEvidence=native_policy or dict(certificates=certificates,extraEpisodes=extras),controlLockWitnesses=lock_witnesses,events=events,controls=blocks,motifs=motifs,transitions=transitions,
        comparisonSegments=comparison_segments,comparisonEvidenceRevision='whole-maximal-hand-runs/1',
        comparisonMethods=comparison_methods,comparisonMethodRevision='whole-selected-method-and-control-composition/1',
        sourceSegments=source_segments,sourceQualityRevision='execution-source-quality/1',
        actualPhysicalConsumptions=physical_consumptions,
        scoringLedger=dict(expectedScoreWeight=source['scoreCount'],replayedScoreWeight=sum(weights[k] for k in actual_ids),
            missingScoreWeight=sum(weights[k] for k in source_ids-actual_ids),expectedJudgments=len(source_ids),replayedJudgments=len(actual_ids)),
        physicalInputLedger=dict(expectedDiscreteInputs=len(expected_downs),consumedDiscreteInputs=len(actual_downs),physicalConsumptionEvidence=physical_method,
            missingDiscreteSources=sorted(expected_downs-actual_downs),physicalContactEpisodes=len(contacts),
            contactsWithoutJudgmentHits=[key for key in contacts if not by_contact[key]],
            zeroScoreDiscreteInputs=sum(o['scorePerJudgment']==0 for o in discrete),
            consumedZeroScoreDiscreteInputs=sum(objects[key]['scorePerJudgment']==0 for key in actual_downs)),
        contactTable={k:dict(finger=c['finger'],startMs=c['startMs'],endMs=c['endMs'],path=c['path']) for k,c in contacts.items()},
        ledger=dict(sourceJudgments=len(source_ids),replayedJudgments=len(actual_ids),scoreCount=source['scoreCount'],
            physicalDiscreteInputs=len(discrete),scoreZeroPhysicalInputs=sum(o['scorePerJudgment']==0 for o in discrete),
            auxiliaryObjects=sum(o['auxiliary'] for o in source['objects']),missingJudgments=missing),
        traceLedgerStatus='complete' if not missing and expected_downs<=actual_downs and report['status']=='valid' and not report.get('issues') and audit is not None and not audit.get('ambiguities') and policy in ('two-index-witness','necessary-chord-certified','optional-technique-certified') else 'incomplete',
        techniqueProofStatus='unresolved' if unknown else 'registered-motifs-accounted',
        traceLedgerMeaning='Replay and physical-input accounting only; does not assert technique necessity or optimality',
        explanationStatus='unresolved' if missing or unknown or policy=='two-index-search-unresolved' else 'trace-complete',
        techniqueInvocations=plan.get('techniqueInvocations',[]),arcHandExemptions=report.get('arcHandExemptions'),
        unresolvedMotifs=unknown,referenceStatus='not-evaluated',globalDyeAudit=dye_status,
        mechanismUncertainty=audit.get('remainingMechanismUncertainty',[]) if audit else ['global-dye-not-replayed'],
        dyeAmbiguities=audit.get('ambiguities',[]) if audit else [],bAccepted=False,
        definitions=spec,counts=dict(events=len(events),controls=len(blocks),motifs=len(motifs),transitions=len(transitions),
            unresolvedMotifs=len(unknown),extraEpisodes=len(extras),techniques=dict(Counter(m['kind'] for m in motifs))))
