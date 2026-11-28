"""Typed, bounded inference for scalar research models, separate from aspect scores."""
import hashlib
from arcaea.common import json_codec as json
from pathlib import Path
import numpy as np
import torch
from arcaea.model.total_encoding import tensors,VERSION
from arcaea.model.total_networks import TotalDifficultyModel
from arcaea.model.total_training import batch_records,linear_columns
from arcaea.common.runtime import digest


def source_semantics():
    return 'total-proposal/1'

class TotalPredictor:
    def __init__(self,path,device='cpu'):
        self.path=Path(path).resolve();self.manifest=json.loads(self.path.read_text());self.device=device;self.members=[]
        m=self.manifest
        if m.get('format')!='arcaea-total-candidate/1' or m.get('modelRole')!='total-difficulty' or m.get('featureVersion')!=VERSION:raise ValueError('Incompatible total model or source')
        if not 1<=len(m['members'])<=6 or abs(sum(x['mixtureWeight'] for x in m['members'])-1)>1e-8:raise ValueError('Invalid scalar ensemble')
        for member in m['members']:
            weights=(self.path.parent/member['weights']).resolve()
            if not weights.is_relative_to(self.path.parent):raise ValueError('Unsafe or changed total weights')
            model=TotalDifficultyModel(**member['spec']).to(device);model.load_state_dict(torch.load(weights,map_location=device,weights_only=True));model.eval();self.members.append((model,member))
    def predict_tensors(self,records):
        if not 1<=len(records)<=8:raise ValueError('Total inference batch must contain 1..8 charts')
        result=np.zeros(len(records),dtype=np.float64)
        with torch.inference_mode():
            for model,member in self.members:
                values=[]
                for record in records:
                    batch=batch_records([record],member['normalizer'],self.device);raw=float(model(batch).mean().cpu())
                    if member['baseline']:
                        base=member['baseline'];x=linear_columns(record['summary']);raw+=float(base['parameters'][0]+np.dot(x/np.asarray(base['reference']),base['parameters'][1:]))
                    values.append(raw)
                result+=member['mixtureWeight']*np.asarray(values)
        if not np.isfinite(result).all():raise ValueError('Nonfinite scalar prediction')
        return np.maximum(7.,result).tolist()
    def predict(self,inputs):
        encoded=[]
        for event,physical in inputs:
            encoded.append(tensors(event,physical))
        return self.predict_tensors(encoded)
