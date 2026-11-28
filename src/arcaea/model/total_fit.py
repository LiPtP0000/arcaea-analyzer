#!/usr/bin/env python3
"""Experimental monotone total fit after freezing an eight-output extractor.

This module never imports/trains an AspectModel. Constants cannot backpropagate
into the eight heads. Coarse 7.x labels constrain [7,8], never a made-up point.
"""
import argparse
from arcaea.common import json_codec as json
from pathlib import Path
import numpy as np
from scipy.optimize import lsq_linear
from arcaea.common.runtime import AXES,DEFINITION_VERSION,atomic_json,guard_resources
from arcaea.model.folds import song_group

def fit(rows,ridge=.01):
    guard_resources()
    raw=np.asarray([[r['features'][k] for k in AXES] for r in rows],dtype=float)
    if not np.isfinite(raw).all() or (raw<0).any():raise ValueError('Invalid frozen extractor outputs')
    reference=np.maximum(raw.max(0),1e-6)
    x=np.c_[np.ones(len(raw)),np.log1p(raw)/np.log1p(reference)]
    labels=np.asarray([r['constant'] for r in rows],dtype=float)
    lower=np.where((labels>=7)&(labels<8),7,labels)
    upper=np.where((labels>=7)&(labels<8),8,labels)
    regularizer=np.c_[np.zeros(8),np.sqrt(ridge)*np.eye(8)]
    augmented=np.r_[x,regularizer]
    parameters=np.r_[float(np.mean(lower)),np.zeros(8)]
    for iteration in range(64):
        target=np.clip(x@parameters,lower,upper)
        solution=lsq_linear(augmented,np.r_[target,np.zeros(8)],
                            bounds=(np.r_[-np.inf,np.zeros(8)],np.full(9,np.inf)),
                            max_iter=200,tol=1e-9)
        if not solution.success:raise RuntimeError('Bounded total-fit solver did not converge')
        delta=np.max(abs(solution.x-parameters));parameters=solution.x
        if delta<1e-8:break
    return dict(reference=dict(zip(AXES,reference.tolist())),parameters=parameters.tolist(),
                ridge=ridge,iterations=iteration+1,transform='log1p',loss='interval-squared-error',
                method='nonnegative-additive-frozen-extractor/1')

def predict(model,row):
    x=np.asarray([row['features'][k] for k in AXES]);reference=np.asarray([model['reference'][k] for k in AXES])
    return max(7.,model['parameters'][0]+float(np.dot(model['parameters'][1:],np.log1p(x)/np.log1p(reference))))

def train(snapshot,output):
    if snapshot.get('definitionVersion')!=DEFINITION_VERSION:
        raise ValueError('A frozen extractor identity and current definition version are required')
    rows=snapshot['rows']
    if len(rows)<40 or len({r['song_id'] for r in rows})<20:
        raise ValueError('Need at least 40 charts and 20 song groups for this research fit')
    held=[];selection=[]
    for outer in range(5):
        train=[r for r in rows if song_group(r['song_id'])!=outer]
        test=[r for r in rows if song_group(r['song_id'])==outer]
        if not train or not test:raise ValueError('All five frozen outer song folds must be populated')
        candidates=[]
        for ridge in (.001,.01,.1):
            errors=[]
            for inner in range(3):
                a=[r for r in train if song_group(r['song_id'],3,'total-inner')!=inner]
                b=[r for r in train if song_group(r['song_id'],3,'total-inner')==inner]
                if not a or not b:continue
                model=fit(a,ridge)
                for row in b:
                    estimate=predict(model,row);label=row['constant'];errors.append(max(7-estimate,estimate-8,0) if 7<=label<8 else abs(estimate-label))
            if errors:candidates.append((float(np.mean(errors)),ridge))
        if not candidates:raise ValueError('Inner song folds are insufficient')
        _,ridge=min(candidates);selection.append(ridge);model=fit(train,ridge)
        for row in test:held.append(dict(id=row['id'],song_id=row['song_id'],constant=row['constant'],estimate=predict(model,row),fold=outer))
    # Choose the final regularization from inner validation decisions only.
    ridge=max(set(selection),key=lambda r:(selection.count(r),r))
    result=dict(format='arcaea-neural-total-candidate/1',extractorSha256=snapshot['extractorSha256'],
                definitionVersion=DEFINITION_VERSION,model=fit(rows,ridge),heldOut=held,
                publicationEligible=False,scaleCalibrated=False,
                requiredBeforeRelease=['Human scale anchors','Eight-axis controlled tests','Independent label review','Release contract validation'])
    atomic_json(output,result);return result

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--input',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();train(json.loads(args.input.read_text()),args.output)
