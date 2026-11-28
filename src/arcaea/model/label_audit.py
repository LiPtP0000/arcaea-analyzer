"""Read-only human-label provenance checks. Does not certify game semantics."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
from collections import Counter, defaultdict
import hashlib
from arcaea.common import json_codec as json
from pathlib import Path
import sqlite3

from arcaea.model.folds import song_group
from arcaea.common.runtime import AXES, DEFINITION_VERSION, digest, guard_resources


def ranking_conflicts(tasks, annotations):
    """Find exact-window contradictions, including strict cycles after tying nodes."""
    result=[]
    for axis in AXES:
        parent={};edges=[]
        def root(node):
            parent.setdefault(node,node)
            while parent[node]!=node:
                parent[node]=parent[parent[node]];node=parent[node]
            return node
        def key(ref):return (ref['sha'],ref['startMs'],ref['endMs'])
        for row in annotations:
            a=row['payload'];t=tasks.get(a['taskId'])
            if not t or t['axis']!=axis or a['answer']=='unsure':continue
            left,right=key(t['left']),key(t['right'])
            if a['answer']=='tie':parent[root(left)]=root(right)
            else:edges.append((left,right,t['id']) if a['answer']=='left' else (right,left,t['id']))
        graph=defaultdict(set)
        for left,right,id in edges:
            l,r=root(left),root(right)
            if l==r:result.append(dict(axis=axis,type='strict-order-conflicts-with-tie',taskId=id))
            graph[l].add(r)
        active,done=set(),set()
        def cycle(node):
            if node in active:return True
            if node in done:return False
            active.add(node)
            if any(cycle(other) for other in graph.get(node,())):return True
            active.remove(node);done.add(node);return False
        if any(cycle(node) for node in list(graph) if node not in done):
            result.append(dict(axis=axis,type='strict-ranking-cycle'))
    return result


def audit(database, core_hash, confirmations):
    db=sqlite3.connect(Path(database).resolve().as_uri()+'?mode=ro',uri=True);db.row_factory=sqlite3.Row
    tasks_rows=[dict(r) for r in db.execute('SELECT * FROM annotation_tasks ORDER BY id')]
    tasks={r['id']:json.loads(r['payload']) for r in tasks_rows}
    annotations=[dict(r) for r in db.execute('SELECT a.* FROM annotations a WHERE revision=(SELECT max(b.revision) FROM annotations b WHERE b.task_id=a.task_id) ORDER BY a.id')]
    for row in annotations:row['payload']=json.loads(row['payload'])
    charts=[dict(r) for r in db.execute('SELECT * FROM charts WHERE deleted=0 ORDER BY id')]
    by_chart={c['id']:c for c in charts};issues=[];hashed={};checked_artifacts={};pairs=[]
    counts={a:dict(tasks=0,submitted=0,usable=0,answers={},outerFolds={},innerFolds={}) for a in AXES}
    for task in tasks.values():counts[task['axis']]['tasks']+=1
    for row in annotations:
        guard_resources()
        a=row['payload'];t=tasks.get(row['task_id'])
        if not t or a.get('taskId')!=row['task_id'] or a.get('answer') not in ('left','right','tie','unsure'):
            issues.append(dict(taskId=row['task_id'],issue='invalid-task-or-answer'));continue
        axis=t['axis'];label=a['answer'];count=counts[axis]
        count['submitted']+=1;count['answers'][label]=count['answers'].get(label,0)+1
        if not isinstance(a.get('notes',''),str) or a.get('definitionVersion')!=DEFINITION_VERSION or t['definitionVersion']!=DEFINITION_VERSION:
            issues.append(dict(taskId=t['id'],issue='invalid-notes-or-definition'))
        groups=[];songs=[];hashes=[]
        for side in ('left','right'):
            ref=t[side];chart=by_chart.get(ref['chartId'])
            if not chart:
                issues.append(dict(taskId=t['id'],side=side,issue='changed-chart'));continue
            artifact=db.execute('SELECT path FROM artifacts WHERE input_sha=? AND stage=? AND dependency_sha=? ORDER BY created DESC',
                                (ref['sha'],'event-measurements',core_hash)).fetchone()
            if not artifact:issues.append(dict(taskId=t['id'],side=side,issue='missing-current-artifact'));continue
            path=Path(artifact['path']).resolve()
            if not path.is_relative_to(Path(database).resolve().parent/'artifacts'):
                # Audits may use a snapshot DB whose artifacts remain in the managed state directory.
                state=PROJECT_ROOT/'runtime/artifacts'
                if not path.is_relative_to(state):issues.append(dict(taskId=t['id'],issue='artifact-path-outside-state'));continue
            if str(path) not in checked_artifacts:
                record=json.loads(path.read_text())
                checked_artifacts[str(path)]={k:record[k] for k in ('affSha256','coreHash','startMs','durationMs')}
            bounds=checked_artifacts[str(path)]
            if not bounds['startMs']<=ref['startMs']<ref['endMs']<=bounds['durationMs']:
                issues.append(dict(taskId=t['id'],side=side,issue='invalid-artifact-or-window'))
            if t.get('selectionEvidence'):
                from arcaea.model.multi_review import validate_evidence
                validate_evidence(json.loads(path.read_text()),ref,t['selectionEvidence'][side])
            song=chart['song_id'];songs.append(song);hashes.append(ref['sha']);groups.append((song_group(song),song_group(song,3,'inner')))
        if len(groups)!=2 or groups[0]!=groups[1]:issues.append(dict(taskId=t['id'],issue='cross-fold-or-invalid-pair'));continue
        if label!='unsure':
            count['usable']+=1;outer,inner=groups[0]
            for name,i in [('outerFolds',outer),('innerFolds',inner)]:count[name][str(i)]=count[name].get(str(i),0)+1
            pairs.append(dict(axis=axis,fold=outer,inner=inner,songs=songs,hashes=hashes))
    missing=[]
    for outer in range(5):
        train=[p for p in pairs if p['fold']!=outer];test=[p for p in pairs if p['fold']==outer]
        for field in ('songs','hashes'):
            if {v for p in train for v in p[field]} & {v for p in test for v in p[field]}:
                issues.append(dict(issue='outer-fold-source-leakage',field=field,fold=outer))
        cells=[('outer-train',train),('outer-test',test)]
        for inner in range(3):cells += [(f'inner-{inner}-train',[p for p in train if p['inner']!=inner]),(f'inner-{inner}-validation',[p for p in train if p['inner']==inner])]
        for cell,subset in cells:
            for axis in AXES:
                if not any(p['axis']==axis for p in subset):missing.append(dict(outerFold=outer,cell=cell,axis=axis))
    confirmed=[]
    for confirmation in confirmations:
        row=next((r for r in annotations if r['task_id']==confirmation['taskId']),None)
        if not row or row['payload']['answer']!=confirmation['answer']:issues.append(dict(taskId=confirmation['taskId'],issue='explicit-confirmation-mismatch'))
        else:confirmed.append(confirmation)
    conflicts=ranking_conflicts(tasks,annotations)
    quick=db.execute('PRAGMA quick_check').fetchone()[0];fk=list(db.execute('PRAGMA foreign_key_check'))
    if quick!='ok' or fk:issues.append(dict(issue='database-integrity'))
    label_sha=hashlib.sha256(json.dumps(annotations,sort_keys=True).encode()).hexdigest()
    request=dict(root=str(PROJECT_ROOT),state=str(PROJECT_ROOT/'runtime'),
                 coreHash=core_hash,charts=charts,tasks=tasks_rows,annotations=annotations)
    report=dict(tasks=len(tasks),submitted=len(annotations),pending=len(tasks)-len(annotations),byAxis=counts,
                usableComparisons=sum(v['usable'] for v in counts.values()),directionalComparisons=sum(v['answers'].get('left',0)+v['answers'].get('right',0) for v in counts.values()),
                ties=sum(v['answers'].get('tie',0) for v in counts.values()),unsure=sum(v['answers'].get('unsure',0) for v in counts.values()),
                issues=issues,rankingConflicts=conflicts,missingFoldCells=missing,confirmedCases=confirmed,labelDigest=label_sha,
                distinctAffFilesHashed=len(hashed),quickCheck=quick,allAnswersStructurallyValid=not issues,
                comparisonCoveragePassed=not missing and all(v['usable']>=10 for v in counts.values()),
                independentHumanReliabilityEstablished=False,sourceAnswersModified=False)
    db.close();return report,request
