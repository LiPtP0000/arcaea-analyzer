"""Reusable endurance conversion utilities; no standalone experimental runner."""
import copy
import numpy as np

def selected_records(records, tau):
    selected = copy.deepcopy(records)
    for r in selected:
        r['features']['endurance'] = r['components'][f'endurance.tau{tau}']
        r.pop('visualContext', None)
    return selected

def structure(source, omit=False):
    low = copy.deepcopy(source['predictor']['lowModel'])
    low['definition'] = [d for d in low['definition'] if d['axis'] != 1]
    if not omit:
        low['definition'].insert(2, dict(feature='endurance', start=0, end=None, axis=1))
    low['components'] = list(dict.fromkeys(d['feature'] for d in low['definition'] if '.' in d['feature']))
    low['reference'] = {k: v for k, v in low['reference'].items() if not k.startswith('endurance.')}
    low['method'] = 'nonnegative-additive'
    low.pop('enduranceTauSeconds',None)
    low.pop('lowerAnchor', None)
    return low

def training_reference(low, rows, mask):
    low = copy.deepcopy(low)
    # Only the newly defined measurement gets a new reference. Other axes keep
    # their frozen historical units; this exposure is disclosed in the report.
    low['reference']['endurance'] = max(1e-9, max(r['features']['endurance'] for r, use in zip(rows, mask) if use))
    return low
