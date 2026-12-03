"""Replay an explicit real-chart low-Arc/upper-arctap reference recipe.

The caller supplies an AFF and actual authored interval. Contacts are generated
from the fresh native Source, not historical solutions. This validates the
elicited technique on a passage, not acceptance of the entire chart.
"""
import argparse
import json
from pathlib import Path

from arcaea.app.pipeline import native, rule_definitions
from arcaea.execution.hand_standard import assess_plan
from arcaea.execution.representative_survey import arc_target


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--aff',required=True,type=Path)
    parser.add_argument('--start-aff-ms',required=True,type=float)
    parser.add_argument('--end-aff-ms',required=True,type=float)
    parser.add_argument('--out',required=True,type=Path)
    args=parser.parse_args();args.out.parent.mkdir(parents=True,exist_ok=True)
    work=args.out.parent/'anchor-processes'
    source=native('judgment',args.aff,timeout=30,work=work)
    lo=args.start_aff_ms-source['timeOriginMs'];hi=args.end_aff_ms-source['timeOriginMs']
    if hi<=lo:raise ValueError('The reference interval must be positive')
    rules=rule_definitions();geometry=rules['judgment.json']['geometry']
    hands=rules['execution.json']['arcHandAssignment']['colorToHand']
    arcs=[o for o in source['objects'] if o['kind']=='arc' and not o['auxiliary'] and o['timeMs']>=lo and o['endMs']<=hi]
    taps=sorted((o for o in source['objects'] if o['kind']=='sky' and lo<=o['timeMs']<=hi),key=lambda o:(o['timeMs'],o['point'][0]))
    if not arcs or not taps:raise ValueError('The interval must contain full Arc units and arctaps')
    contacts=[];objects={o['id']:o for o in source['objects']};selected={o['id'] for o in arcs}
    # Preserve complete native color groups at the cut. Starting a new touch
    # exactly at the chosen interval can create partial predecessor control.
    groups=[g for g in source['colorGroups'] if selected.intersection(g['sources'])]
    for group in groups:
        members=sorted((objects[o] for o in group['sources']),key=lambda o:(o['timeMs'],o['id']))
        path=[]
        for arc in members:
            if path and arc['timeMs']<path[-1]['timeMs']:raise ValueError('Branched reference groups require a different recipe')
            clocks=[arc['timeMs']];time=arc['timeMs']
            while time+8<arc['endMs']:time+=8;clocks.append(time)
            clocks.append(arc['endMs'])
            for time in clocks:
                knot=dict(timeMs=time,point=arc_target(arc,time))
                if path and time==path[-1]['timeMs']:
                    if any(abs(a-b)>1e-9 for a,b in zip(knot['point'],path[-1]['point'])):raise ValueError('Discontinuous reference seam')
                    continue
                path.append(knot)
        hand=hands[str(int(group['color']))]
        contacts.append(dict(id='ref-'+members[0]['id'],finger=hand+'.thumb',startMs=path[0]['timeMs'],endMs=path[-1]['timeMs'],
                             pressSource=None,sources=group['sources'],path=path))
    initial_hand='R' if taps[0]['point'][0]>.5 else 'L'
    for i,tap in enumerate(taps):
        hand=initial_hand if i%2==0 else ('L' if initial_hand=='R' else 'R')
        contacts.append(dict(id='ref-'+tap['id'],finger=hand+'.index',startMs=tap['timeMs'],endMs=tap['timeMs']+8,
                             pressSource=tap['id'],sources=[tap['id']],path=[dict(timeMs=tap['timeMs'],point=tap['point']),dict(timeMs=tap['timeMs']+8,point=tap['point'])]))
    checked=native('check',args.aff,plan=dict(format='execution-plan/2',contacts=contacts),timeout=30,work=work)
    assessment=assess_plan(source,checked)
    target_ids={t['id'] for t in taps}
    hits={h['source'] for h in checked['report']['judgmentHits']}
    interval_issues=[r for r in checked['report']['issues'] if lo<=r['startMs']<=hi]
    result=dict(format='real-hand-technique-reference/1',aff=str(args.aff),affIntervalMs=[args.start_aff_ms,args.end_aff_ms],
                contactsGeneratedFrom='Fresh native Source and explicit user technique; no historical contacts',
                handStandard=assessment,arctapsExpected=len(taps),arctapsHit=len(target_ids&hits),
                intervalReplayIssues=interval_issues,wholeChartAccepted=False,
                scope='This explicit passage recipe only; untouched chart sections remain unresolved')
    args.out.write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps({k:result[k] for k in ['arctapsExpected','arctapsHit','intervalReplayIssues']}))
    print(json.dumps(dict(handStandard=assessment['status'],stable=assessment['stable'])))
    return 0 if assessment['stable'] and not interval_issues and len(target_ids&hits)==len(taps) else 1


if __name__=='__main__':raise SystemExit(main())
