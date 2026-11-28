"""Evaluate frozen fatigue predictions without fitting to a person's answers."""
from __future__ import annotations
import numpy as np


def evaluate(manifest,answers,repeats=2000):
    tasks=manifest['tasks'];primary=[t for t in tasks if t['role']=='validation'];models=list(primary[0]['private']['frozenPredictions'][0]) if primary else []
    report={};coverage=dict(planned=len(primary),answered=sum(t['public']['id'] in answers for t in primary),unsure=0,ties=0,decisive=0)
    for t in primary:
        a=answers.get(t['public']['id'],{}).get('answer')
        if a=='unsure':coverage['unsure']+=1
        elif a=='tie':coverage['ties']+=1
        elif a in ('left','right'):coverage['decisive']+=1
    for model in models:
        judged=[];ties=[]
        for t in primary:
            public=t['public'];private=t['private'];answer=answers.get(public['id'],{}).get('answer');p=[s[model] for s in private['frozenPredictions']];diff=p[0]-p[1];prediction='tie' if abs(diff)<=1e-9 else 'left' if diff>0 else 'right'
            row=dict(taskId=public['id'],answer=answer,prediction=prediction,difference=diff,songs=private['songs'])
            if answer in ('left','right'):judged.append(dict(row,correct=prediction==answer))
            elif answer=='tie':ties.append(row)
        accuracy=float(np.mean([r['correct'] for r in judged])) if judged else None;low=high=None
        if judged:
            songs=sorted({s for r in judged for s in r['songs']});rng=np.random.default_rng(43019);boot=[]
            for _ in range(repeats):
                draw=rng.integers(len(songs),size=len(songs));weights=np.bincount(draw,minlength=len(songs));lookup=dict(zip(songs,weights));edge=np.array([np.mean([lookup[s] for s in r['songs']]) for r in judged]);n=float(edge.sum())
                if n:boot.append(float(edge@np.array([r['correct'] for r in judged])/n))
            low,high=map(float,np.quantile(boot,[.025,.975]))
        report[model]=dict(n=len(judged),accuracy=accuracy,low=low,high=high,ties=ties,pairs=judged,uncertainty='descriptive song-weighted bootstrap; one rater; no multiple-comparison correction')
    repeats_report=[];by_id={t['public']['id']:t for t in tasks}
    for t in tasks:
        if t['role']!='repeat':continue
        original=by_id[t['private']['repeatOf']];a=answers.get(original['public']['id'],{}).get('answer');b=answers.get(t['public']['id'],{}).get('answer')
        def canonical(task,answer):
            if answer not in ('left','right'):return answer
            ref=task['public'][answer];return (ref['chartId'],ref['startMs'],ref['endMs'])
        known=a is not None and b is not None and 'unsure' not in (a,b)
        repeats_report.append(dict(taskId=t['public']['id'],original=original['public']['id'],answered=a is not None and b is not None,consistent=canonical(original,a)==canonical(t,b) if known else None))
    status='pending-human-answers' if coverage['answered']<len(primary) else 'primary-complete-repeats-pending' if any(not r['answered'] for r in repeats_report) else 'pilot-complete'
    return dict(coverage=coverage,models=report,repeats=repeats_report,status=status,predictionsRefitted=False,publicationEligible=False)
