"""Selected-model raw physical inputs, independent of labels and batch size."""
import math


def transform_raw(raw, model):
    state = model['preprocessing']
    values = dict(raw)
    values['burst_same_finger'] = math.sqrt(raw['burst_same_finger'])
    if model.get('normalization') == 'log1-ratio':
        values['bonus_instant'] = max(0., raw['bonus_event'] - state['bonusGate'])
    else:
        values['bonus_instant'] = max(0., math.log1p(raw['bonus_event']) -
            math.log1p(state['bonusComponentRawGates'][0])) / math.log1p(state['bonusComponentScales'][0])
    return {key: values[key] for key in model['features']}
