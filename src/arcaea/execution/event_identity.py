"""Stable comparison identities; actual native reports are never rewritten."""
from collections import Counter
import json

CLOCK_FIELDS={'timeMs','startMs','endMs','actualTimeMs','hitTimeMs'}

def event_key(event):
    return json.dumps({k:v for k,v in event.items() if k not in CLOCK_FIELDS},sort_keys=True,separators=(',',':'))

def event_rows(events):
    return Counter(event_key(e) for e in events)

def rule_events(report,actual_hand_events=None,ignored=()):
    ledger=actual_hand_events or report.get('arcHandActualEvents')
    out=Counter(event_key(e) for e in report.get('issues',[]) if e['rule'] not in ignored and not(e['rule']=='E007' and ledger is not None))
    if ledger is not None and 'E007' not in ignored:
        out.update({'E007:actual:'+k:n for k,n in ledger['ledger'].items()})
    return out
