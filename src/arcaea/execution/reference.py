"""Compare saved actual hand roles with frozen video/AFF reference clips."""
from collections import Counter
import gzip
from pathlib import Path
import sqlite3

from arcaea.common import json_codec as json
from arcaea.common.runtime import atomic_json,guard_resources


def reference_policy_scope(source,clip,mapping,packet_ms,base_fingers):
    """Source/reference-only scope proof; never consult candidate hand choices.

    A two-down video packet assigning both inputs to one logical hand needs an
    extra finger (or a forbidden roll). With no continuing control obligation,
    that extra cannot borrow a necessary three/four-down certificate. Keep the
    original observations and raw errors; qualify this conflict separately.
    """
    actions=[dict(status='unresolved-reference-policy',reason='Source or profile unavailable') for _ in clip['actions']]
    result=dict(method='source-only-reference-finger-scope/1',actions=actions,packets=[])
    if source is None or packet_ms is None or set(base_fingers or [])!={'L.index','R.index'} or source.get('issues'):
        return result
    discrete=sorted((o for o in source['objects'] if o['kind'] in ('tap','sky')),key=lambda o:o['timeMs'])
    packets=[];packet_of={};origin=source.get('timeOriginMs',0)
    for obj in discrete:
        if not packets or obj['timeMs']>packets[-1][0]['timeMs']+packet_ms:packets.append([])
        packets[-1].append(obj);packet_of[obj['id']]=len(packets)-1
    grouped={}
    for index,action in enumerate(clip['actions']):
        key=action['sourceKey']
        found=[o for o in discrete if o['kind']==key['kind'] and abs(o['timeMs']+origin-key['rawTimeMs'])<1e-6 and
               all(abs(x-y)<1e-6 for x,y in zip(o['point'],key['point']))]
        if len(found)!=1:
            actions[index]=dict(status='unresolved-reference-policy',reason='Reference source is not uniquely mapped');continue
        obj=found[0];grouped.setdefault(packet_of[obj['id']],[]).append((index,obj,action))
    objects={o['id']:o for o in source['objects']}
    for pi,observations in grouped.items():
        packet=packets[pi];ids={o['id'] for o in packet}
        entry=dict(packet='reference-packet-'+str(pi),sources=sorted(ids),rawTimeMs=packet[0]['timeMs']+origin)
        reason='Reference packet is incomplete or repeats a source'
        complete=len(observations)==len(ids) and {o['id'] for _,o,_ in observations}==ids
        windows=[w for t in source['judgments'] if t['source'] in ids for w in t.get('contactWindows',[])]
        status='unresolved-reference-policy'
        if complete and windows:
            a=min(w[0] for w in windows);b=max(w[1] for w in windows)
            continuous={o['id'] for o in source['objects'] if o['kind'] in ('arc','hold')}
            nominal=any(objects[key]['timeMs']<=b and objects[key]['endMs']>=a for key in continuous)
            available=any(max(a,w[0])<=min(b,w[1]) for t in source['judgments'] if t['source'] in continuous for w in t.get('contactWindows',[]))
            if nominal or available:reason='Continuing control needs a separate necessity proof; keep this reference in the scored scope'
            else:
                counts=Counter(mapping.get(action.get('channel')) for _,_,action in observations)
                known_extras=sum(max(0,counts[hand]-1) for hand in ('L','R'))
                quota=max(0,len(packet)-2)
                status='out-of-policy-reference' if known_extras>quota else 'policy-compatible'
                reason='Same-hand down lower bound exceeds necessary extras of the complete fresh packet' if known_extras>quota else 'No demonstrated extra-finger conflict'
                entry.update(knownHandCounts={hand:counts[hand] for hand in ('L','R')},minimumKnownExtraFingers=known_extras,
                    sourceFreshInputs=len(packet),maximumNecessaryExtrasWithoutControls=quota,
                    pureIntervalRawMs=[a+origin,b+origin],continuousNominalOverlap=False,continuousWindowOverlap=False)
        entry.update(status=status,reason=reason);result['packets'].append(entry)
        for index,_,_ in observations:actions[index]=dict(status=status,packet=entry['packet'],reason=reason)
    return result


def compare(directory,reference):
    guard_resources();directory=Path(directory).resolve()
    manifest=json.loads((directory/'manifest.json').read_bytes())
    reference=json.loads(Path(reference).read_bytes())
    if reference['format']!='execution-video-reference/1':raise ValueError('Unsupported reference format')
    rows={r['id']:r for r in manifest['rows']};mapping=reference['channelToLogicalHand']
    db=sqlite3.connect((Path(manifest['dataDirectory'])/'index.sqlite3').as_uri()+'?mode=ro',uri=True)
    def artifact(stage,key):
        found=db.execute('SELECT path FROM artifacts WHERE stage=? AND key=?',(stage,key)).fetchone()
        if not found:raise ValueError('Missing '+stage+' reference artifact')
        with gzip.open(found[0],'rb') as stream:return json.loads(stream.read())
    clips=[]
    try:
        for clip in reference['clips']:
            saved=rows.get(clip['chartId']);actions=[];source=plan=None
            if saved and all(k in saved.get('artifacts',{}) for k in ('judgment','execution')):
                source=artifact('judgment',saved['artifacts']['judgment']);plan=artifact('execution',saved['artifacts']['execution'])
            contacts={c['id']:c for c in plan['contacts']} if plan else {}
            objects={o['id']:o for o in source['objects']} if source else {}
            actual={h['source']:h for h in plan['report']['judgmentHits'] if objects[h['source']]['kind'] in ('tap','sky')} if plan else {}
            decks=manifest.get('configuration',{}).get('rules',{})
            packet_ms=decks.get('techniques.json',{}).get('taxonomy',{}).get('packetMs')
            base_fingers=decks.get('execution.json',{}).get('profile',{}).get('baseFingers')
            scope=reference_policy_scope(source,clip,mapping['mapping'],packet_ms,base_fingers)
            for ai,expected in enumerate(clip['actions']):
                key=expected['sourceKey'];item=dict(sourceKey=key,channel=expected.get('channel'),evidence=expected.get('evidence'),status='not-in-run')
                item['referencePolicy']=scope['actions'][ai]
                hand=mapping['mapping'].get(expected.get('channel'));item['expectedLogicalHand']=hand
                if source:
                    matches=[o for o in source['objects'] if o['kind']==key['kind'] and abs(o['timeMs']+source.get('timeOriginMs',0)-key['rawTimeMs'])<1e-6 and all(abs(x-y)<1e-6 for x,y in zip(o['point'],key['point']))]
                    if len(matches)!=1:item['status']='unmapped-source'
                    else:
                        o=matches[0];item['source']=o['id'];hit=actual.get(o['id']);item['status']='missing-actual-input'
                        if hit:
                            c=contacts[hit['contact']];item.update(actualHand=c['finger'][0],actualFinger=c['finger'],contact=c['id'],actualRawTimeMs=hit['timeMs']+source.get('timeOriginMs',0),entryMs=c['startMs'],releaseMs=c['endMs'])
                            item['status']='unknown-reference-hand' if hand is None else 'match' if hand==item['actualHand'] else 'hand-conflict'
                actions.append(item)
            counts=dict(Counter(a['status'] for a in actions));total=len(actions);matches=counts.get('match',0)
            clips.append(dict(id=clip['id'],chartId=clip['chartId'],split=clip['split'],videoSeconds=clip['videoSeconds'],
                status='match' if matches==total and total else 'unresolved',actions=actions,counts=counts,total=total,
                referencePolicyPackets=scope['packets'],
                globalLegalityStatus=plan['report']['status'] if plan else 'not-in-run',alignment=clip.get('alignment')))
    finally:db.close()
    all_actions=[a for c in clips for a in c['actions']]
    clear=[a for a in all_actions if a['expectedLogicalHand'] is not None]
    clear_matches=sum(a['status']=='match' for a in clear)
    qualified=[a for a in clear if a['referencePolicy']['status']!='out-of-policy-reference']
    qualified_matches=sum(a['status']=='match' for a in qualified)
    counts=Counter(a['status'] for a in all_actions);total=sum(c['total'] for c in clips);matched=counts['match']
    return dict(format='execution-reference-check/1',run=str(directory),source=dict(author=reference.get('author'),bvid=reference.get('bvid'),url=reference.get('url')),
        handIdentity=mapping,clips=clips,counts=dict(counts),actions=total,matchedActions=matched,actionAgreement=matched/total if total else None,
        clipCount=len(clips),matchedClips=sum(c['status']=='match' for c in clips),
        clipAgreement=sum(c['status']=='match' for c in clips)/len(clips) if clips else None,
        clearReferenceActions=len(clear),clearMatchedActions=clear_matches,
        clearHandConflicts=sum(a['status']=='hand-conflict' for a in clear),
        referencePolicySemantics='source-only-reference-finger-scope/1',
        outOfPolicyReferenceActions=sum(a['referencePolicy']['status']=='out-of-policy-reference' for a in all_actions),
        unresolvedReferencePolicyActions=sum(a['referencePolicy']['status']=='unresolved-reference-policy' for a in all_actions),
        policyQualifiedClearReferenceActions=len(qualified),policyQualifiedClearMatchedActions=qualified_matches,
        policyQualifiedClearHandConflicts=sum(a['status']=='hand-conflict' for a in qualified),
        policyQualifiedClearUnresolvedInputs=sum(a['status'] not in ('match','hand-conflict') for a in qualified),
        policyQualifiedClearActionAgreement=qualified_matches/len(qualified) if qualified else None,
        rawMetricsPreserved=True,qualificationUsesCandidateHands=False,
        clearUnresolvedInputs=sum(a['status'] not in ('match','hand-conflict') for a in clear),
        unknownReferenceHands=total-len(clear),clearActionAgreement=clear_matches/len(clear) if clear else None,
        unknownReferenceFingers=sum(a.get('finger') is None for c in reference['clips'] for a in c['actions']),
        usedBySearch=False,bAccepted=False,scope='logical hand roles under the saved channel anchoring; no video-derived Pure-window or physical-finger claim')


def main(args):
    result=compare(args.run,args.references)
    if args.output:atomic_json(args.output,result)
    print(json.dumps({k:result[k] for k in ('format','actions','matchedActions','actionAgreement','clearReferenceActions','clearMatchedActions','clearHandConflicts','clearUnresolvedInputs','unknownReferenceHands','clearActionAgreement',
        'outOfPolicyReferenceActions','policyQualifiedClearReferenceActions','policyQualifiedClearMatchedActions','policyQualifiedClearHandConflicts','policyQualifiedClearUnresolvedInputs','policyQualifiedClearActionAgreement',
        'rawMetricsPreserved','qualificationUsesCandidateHands','clipCount','matchedClips','clipAgreement','counts','handIdentity','bAccepted')},indent=2))
    if args.output:print('Report: '+str(args.output))
    return 0 if result['actions'] and result['matchedActions']==result['actions'] else 1
