"""Locate the first newly lost judgment in two saved plans of the same Source.

This reads fresh-run evidence, without generating from historical contacts or
editing a plan. Source IDs must refer to the same native judgment input.
"""
import argparse
import json
from pathlib import Path

from audit import read_json


def compare(before, after, source):
    old = {h['judgment']: h for h in before['report']['judgmentHits']}
    new = {h['judgment']: h for h in after['report']['judgmentHits']}
    ticks = {t['id']: t for t in source['judgments']}
    objects = {o['id']: o for o in source['objects']}
    lost = sorted(old.keys()-new.keys(), key=lambda t: (ticks[t]['timeMs'], t))
    gained = sorted(new.keys()-old.keys(), key=lambda t: (ticks[t]['timeMs'], t))
    result = dict(beforeIssues=len(before['report']['issues']), afterIssues=len(after['report']['issues']),
                  newlyLostCount=len(lost), newlyGainedCount=len(gained), firstNewlyLost=None)
    if lost:
        tick = ticks[lost[0]]; obj = objects[tick['source']]
        lo = min(w[0] for w in tick['contactWindows']); hi = max(w[1] for w in tick['contactWindows'])
        def context(plan):
            cs = [c for c in plan['contacts'] if c['startMs'] <= hi and c['endMs'] >= lo]
            return dict(contacts=[{k:c.get(k) for k in ('id', 'finger', 'startMs', 'endMs', 'pressSource', 'sources')}
                                  for c in cs],
                        declaredSourceContacts=[c['id'] for c in cs if obj['id'] in c['sources']],
                        scopeSanitizer=plan.get('search', {}).get('scopeSanitizer'),
                        generationBudget=plan.get('search', {}).get('generationBudget'),
                        nativeInitialDraft=plan.get('nativeInitialDraft'),
                        selection=plan.get('selection'))
        result['firstNewlyLost'] = dict(judgment=tick, source=obj, beforeActualHit=old[tick['id']],
                                      before=context(before), after=context(after))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('before', 'after', 'source', 'out'):
        parser.add_argument('--'+name, required=True, type=Path)
    args = parser.parse_args()
    result = compare(read_json(args.before), read_json(args.after), read_json(args.source))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k != 'firstNewlyLost'}))
    if result['firstNewlyLost']:
        first = result['firstNewlyLost']
        print(json.dumps(dict(firstLost=first['judgment']['id'], timeMs=first['judgment']['timeMs'],
                              source=first['source']['id'], beforeHit=first['beforeActualHit'],
                              afterDeclaredContacts=first['after']['declaredSourceContacts'])))


if __name__ == '__main__':main()
