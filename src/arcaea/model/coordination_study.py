"""English-CLI study of one geometric change, training/validation only."""
from pathlib import Path
import copy
import json
import time
import numpy as np
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,write_gz,protections
from arcaea.demands.independent import tail
from arcaea.demands.local_evidence import clip
from arcaea.demands.coordination_witness import VERSION,PARAMETERS,series


def audit(directory,parent):
    if parent is None:raise ValueError('Coordination audit requires --parent development directory')
    if (directory/'coordination-audit.json').exists():raise ValueError('Audit already exists; choose a new directory')
    parent=parent.resolve();contract=read(parent/'contract.json');rows=contract['rows']
    if any(r['split'] not in ('train','validation') for r in rows):raise ValueError('Heldout rows forbidden')
    atomic_json(directory/'protected-before.json',protections())
    atomic_json(directory/'protocol.json',dict(version=VERSION,parentDevelopment=str(parent),parameters=PARAMETERS,
        changedFactor='Event position only: original contact start versus interpolated current-time path point; released contacts use their last point within the unchanged recency gate',
        fixedFactors='Continuous proxy, state, event order, masks, all labels/splits, B and aggregation unchanged',
        finalHeldoutUsed=False,independentValidation=False,modelFitting=False,
        acceptance='Require legacy parity and geometric invariances. Report all developer comparisons. Even accepted geometry does not validate the remaining coordination formula.'))
    human=read(Path(contract['parentRun'])/'inputs/development-annotations.json')
    tasks={r['id']:r for r in human['annotation_tasks']};aspects={r['id']:r for r in human['aspect_tasks']}
    pairs=[]
    for answer,task in [(a,tasks[a['task_id']]) for a in human['annotations']]+[(a,aspects[a['task_id']]) for a in human['aspect_answers'] if 'answer' in json.loads(a['payload'])]:
        p=json.loads(task['payload']);a=json.loads(answer['payload'])
        if p.get('axis')=='coordination' and 'right' in p and a.get('answer') in ('left','right','tie','equal'):
            pairs.append(dict(task=task['id'],left=p['left'],right=p['right'],answer=a['answer']))
    needed={p[side].get('chartId') for p in pairs for side in ('left','right')};clips={};chart_results=[];parity=0.
    spec=contract['formulas'];started=time.time()
    for index,row in enumerate(rows):
        guard_resources();local=read(parent/row['localArtifact']);folder=Path(row['frozenInput'])
        source=read(folder/'source.json.gz');plan=read(folder/'execution.json.gz');origin=source.get('timeOriginMs',0)
        # Invalid paths stay excluded exactly as in the previous local study.
        safe=dict(plan,contacts=[c for c in plan['contacts'] if c['id'] not in local['invalidContacts']])
        starts=np.asarray([e['startMs']-origin for e in local['evidence']]);ends=np.asarray([e['endMs']-origin for e in local['evidence']]);dt=(ends-starts)/1000
        known=np.asarray([e['values']['coordination'] is not None for e in local['evidence']]);baseline=series(safe,starts,ends,PARAMETERS,'contact-start');candidate=series(safe,starts,ends,PARAMETERS,'current-time')
        old=np.asarray([e['values']['coordination'] if k else 0 for e,k in zip(local['evidence'],known)])
        error=float(np.max(np.abs(baseline['values'][known]-old[known]))) if known.any() else 0.;parity=max(parity,error)
        if error>1e-10:raise ValueError('Legacy parity failed for '+row['id'])
        def aggregate(v):return tail(v[known],dt[known],spec['tailFraction'],spec['minimumSupportSeconds']) if known.any() else None
        changed=[]
        for a,b in zip(baseline['events'],candidate['events']):
            if known[a['frame']] and abs(a['value']-b['value'])>1e-10:
                changed.append(dict(timeMs=a['timeMs']+origin,baseline=a,candidate=b,
                    sources={c:local['contactSources'].get(c,[]) for c in a['contactIds']}))
        chart_results.append(dict(id=row['id'],split=row['split'],quality=row['quality']['tier'],officialBand=int(row['official']),
            knownSeconds=float(dt[known].sum()),baseline=aggregate(baseline['values']),candidate=aggregate(candidate['values']),changedEvents=len(changed)))
        if changed:write_gz(directory/'witnesses'/(row['id'].replace(':','--')+'.json.gz'),dict(chartId=row['id'],parameters=PARAMETERS,events=changed))
        if row['id'] in needed:
            revised=copy.deepcopy(local)
            for e,k,v in zip(revised['evidence'],known,candidate['values']):e['values']['coordination']=float(v) if k else None
            clips[row['id']]=(local,revised)
        if (index+1)%100==0:print(f'Coordination geometry audit: {index+1}/{len(rows)} charts',flush=True)
    for p in pairs:
        p['measurements']={}
        for variant,index in [('baseline',0),('current-time',1)]:
            values=[]
            for side in ('left','right'):
                part=p[side];pair=clips.get(part.get('chartId'));v=clip(pair[index],part,'coordination',spec) if pair else dict(value=None,reason='outside-development-partitions')
                values.append(v)
            l,r=(v['value'] for v in values);agreement=None
            if l is not None and r is not None:
                tolerance=.05*max(1,abs(l),abs(r));agreement=abs(l-r)<=tolerance if p['answer'] in ('tie','equal') else l>r+tolerance if p['answer']=='left' else r>l+tolerance
            p['measurements'][variant]=dict(left=values[0],right=values[1],agreement=agreement)
    summary={v:dict(measured=sum(p['measurements'][v]['agreement'] is not None for p in pairs),agreement=sum(p['measurements'][v]['agreement'] is True for p in pairs)) for v in ('baseline','current-time')}
    result=dict(version=VERSION,parameters=PARAMETERS,charts=chart_results,pairs=pairs,summary=summary,legacyMaxAbsoluteDifference=parity,
        finalHeldoutUsed=False,independentValidation=False,modelFitting=False,seconds=time.time()-started,
        decision=dict(geometry='Use current known path positions in subsequent candidates; preserve frozen baseline',wholeFormula='Not accepted: continuous independent-motion duplication and stale crossing state across rest still unresolved'))
    atomic_json(directory/'coordination-audit.json',result)
    after=protections();atomic_json(directory/'protected-after.json',after)
    unchanged=read(directory/'protected-before.json')==after
    atomic_json(directory/'checkpoint.json',dict(stage='coordination-geometry-audited',goalComplete=False,parentDevelopment=str(parent),
        finalHeldoutUsed=False,activeChanged=False,deployed=False,protectedStateUnchanged=unchanged,
        nextAction='Separate inter-hand crossing/transition constraints from independent-hand motion, then develop burst and physical-history driver. Do not reuse consumed final holdout.'))
    lines=['# Coordination event-geometry study','',
        'Training and validation only; no total-score fitting, new B solve or final-heldout evaluation.','',
        f'Legacy parity maximum absolute difference: {parity:.12g}. Charts: {len(rows)}.',
        f'Charts with changed supported events: {sum(c["changedEvents"]>0 for c in chart_results)}.',
        f'Developer pair agreement: {summary}. These pairs are development evidence, not independent validation.','',
        'Only event position changes. The original used the other contact start; the candidate interpolates its current path, or uses its endpoint after release within the unchanged 300 ms gate. Fixed witnesses trace contacts to Source objects.',
        '', 'The current-time geometry corrects an observable geometric error. The full coordination demand remains unaccepted: separate independent movement can still produce a positive relative-speed term, and crossing state survives rests. No candidate total model was replaced.',
        '', 'See coordination-audit.json for every chart and comparison, witnesses/*.json.gz for changed events, and protocol.json for the predeclared factor and parameters.']
    (directory/'report.md').write_text('\n'.join(lines)+'\n')
    print('Coordination geometry: '+str(summary)+'; protected state unchanged: '+str(unchanged))
    return result
