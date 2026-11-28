"""Exploratory residual ablations. The existing total-model sources stay frozen."""
from __future__ import annotations
from arcaea.common.paths import ROOT as PROJECT_ROOT
import hashlib, math, pickle, random, time
from arcaea.common import json_codec as json
from pathlib import Path
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from sklearn.ensemble import HistGradientBoostingRegressor
from arcaea.common.runtime import atomic_json,digest,guard_resources,initialize
from arcaea.model.folds import song_group
from arcaea.model.networks import masked_pool
from arcaea.model.total_training import Inputs,partition,standardize,batch_records,loss_interval,error
from arcaea.model.augmentation import EVENT_DIM,VERSION,note_events
from arcaea.model.total_inference import source_semantics as original_source_semantics
from arcaea.model.total_encoding import tensors

ARMS=('summary','event-bag','event-tcn')
TEACHER=dict(max_iter=200,learning_rate=.03,max_leaf_nodes=7,l2_regularization=1.,early_stopping=False,random_state=17)

def source_semantics():
    return original_source_semantics()+';residual-proposal/1'

class ExperimentInputs(Inputs):
    def __init__(self,path,notes):
        super().__init__(path);self.note_path=Path(notes).resolve();self.notes=json.loads(self.note_path.read_text())
        if self.notes['format']!=VERSION:raise ValueError('Note dataset mismatch')
    def get(self,id,keys):
        if 'events' in keys and 'events' not in self.cache.setdefault(id,{}):
            row=self.notes['rows'][id];path=(self.note_path.parent/row['path']).resolve()
            if not path.is_relative_to(self.note_path.parent):raise ValueError('Note tensor changed')
            with np.load(path,allow_pickle=False) as value:self.cache[id]['events']=value['events']
        return super().get(id,keys)

class ResidualModel(nn.Module):
    def __init__(self,arm,width=32,dropout=.1):
        super().__init__()
        if arm not in ARMS:raise ValueError('Unknown residual arm')
        self.spec=dict(arm=arm,width=width,dropout=dropout);self.arm=arm
        self.summary=nn.Sequential(nn.Linear(417,64),nn.GELU(),nn.Linear(64,64),nn.GELU())
        if arm!='summary':
            self.project=nn.Conv1d(EVENT_DIM,width,1)
            self.layers=nn.ModuleList([nn.Sequential(nn.Conv1d(width,width*2,1),nn.GELU(),nn.Conv1d(width*2,width,1)) if arm=='event-bag' else nn.Conv1d(width,width,3,padding=d,dilation=d) for d in (1,2,4,8,16,32)])
        self.head=nn.Sequential(nn.Linear(65+(width*2 if arm!='summary' else 0),64),nn.GELU(),nn.Dropout(dropout),nn.Linear(64,1))
        nn.init.zeros_(self.head[-1].weight);nn.init.zeros_(self.head[-1].bias)
    def forward(self,batch):
        parts=[self.summary(batch['summary']),batch['baseline'][:,None]]
        if self.arm!='summary':
            mask=batch['event_mask'];x=self.project(batch['events'].transpose(1,2))*mask[:,None,:]
            for layer in self.layers:x=(x+F.gelu(layer(x)))*mask[:,None,:]
            parts.append(masked_pool(x,mask))
        return self.head(torch.cat(parts,-1))

def fit_teacher(data,ids):
    x=np.stack([data.get(i,['summary'])['summary'] for i in ids]);y=np.array([data.by_id[i]['label'] for i in ids]);lo=np.where(y<8,7.,y);hi=np.where(y<8,8.,y);target=hi.copy()
    for _ in range(3):
        guard_resources();model=HistGradientBoostingRegressor(**TEACHER).fit(x,target);target=np.clip(model.predict(x),lo,hi)
    return model

def teacher_values(data,tr,va,folder,deadline):
    folder=Path(folder).resolve();folder.mkdir(parents=True,exist_ok=True)
    signature=hashlib.sha256(json.dumps(dict(source=source_semantics(),dataset=data.manifest['datasetSha256'],train=tr,valid=va,teacher=TEACHER),sort_keys=True).encode()).hexdigest()
    path=folder/(signature+'.json')
    if path.exists():return json.loads(path.read_text())
    started=time.monotonic();groups={i:song_group(data.by_id[i]['group'],3,'residual-teacher') for i in tr};predictions={};audit=[]
    for fold in range(3):
        if time.time()>deadline:raise TimeoutError('Deadline preparing cross-fitted teacher')
        fit=[i for i in tr if groups[i]!=fold];held=[i for i in tr if groups[i]==fold]
        if not held:continue
        fit_groups={data.by_id[i]['group'] for i in fit};held_groups={data.by_id[i]['group'] for i in held}
        if fit_groups&held_groups:raise ValueError('Teacher cross-fit group leakage')
        model=fit_teacher(data,fit);values=model.predict(np.stack([data.get(i,['summary'])['summary'] for i in held]));predictions.update(zip(held,map(float,values)))
        audit.append(dict(trainGroups=sorted(fit_groups),heldGroups=sorted(held_groups)))
    if set(predictions)!=set(tr):raise ValueError('Incomplete teacher cross-fit coverage')
    model=fit_teacher(data,tr)
    if va:predictions.update(zip(va,map(float,model.predict(np.stack([data.get(i,['summary'])['summary'] for i in va])))))
    model_path=folder/(signature+'.pkl')
    with model_path.open('wb') as stream:pickle.dump(model,stream,protocol=5)
    value=dict(predictions=predictions,model=str(model_path),sha256=digest(model_path),train=tr,valid=va,crossFitAudit=audit,seconds=time.monotonic()-started)
    atomic_json(path,value);return value

def train(request,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=True);started=time.monotonic();state=Path(request['state']).resolve()
    for key in ('dataset','notes','teacherCache'):
        if not Path(request[key]).resolve().is_relative_to(state/'studies'):raise ValueError('Ablation path outside studies')
    data=ExperimentInputs(request['dataset'],request['notes']);outer=int(request['outer']);inner=request.get('inner');cfg=request['config'];arm=cfg['family'];seed=int(request.get('seed',17));deadline=request['deadline'];spent=float(request.get('spent_seconds',0.))
    tr,va=partition([r for r in data.rows if r['primary']],outer,inner)
    teacher=teacher_values(data,tr,va,request['teacherCache'],deadline);base=teacher['predictions'];keys=('summary',) if arm=='summary' else ('summary','events');norm=standardize(data,tr,keys)
    device=initialize(seed,request.get('device','cuda'))
    if device.type=='cuda':
        free,total=torch.cuda.mem_get_info()
        if free<2*1024**3:raise RuntimeError('Insufficient GPU headroom')
        torch.cuda.set_per_process_memory_fraction(min(3*1024**3,free-1024**3)/total)
    model=ResidualModel(arm,cfg.get('width',32),cfg.get('dropout',.1)).to(device)
    if sum(p.numel() for p in model.parameters())>1_000_000:raise ValueError('Ablation parameter limit')
    optimizer=torch.optim.AdamW(model.parameters(),lr=cfg['lr'],weight_decay=.01);micro=int(request.get('micro_batch',8));effective=16
    if micro not in (1,2,4,8,16):raise ValueError('Invalid microbatch')
    training_started=time.monotonic();best=float('inf');best_epoch=0;stale=0;best_state={k:v.detach().cpu().clone() for k,v in model.state_dict().items()}
    def guard():
        guard_resources()
        if time.time()>deadline or spent+time.monotonic()-started>480:raise TimeoutError('Ablation fit or study deadline')
    def forward(ids):
        batch=batch_records([data.get(i,keys) for i in ids],norm,device);batch['baseline']=torch.tensor([(base[i]-9.5)/2 for i in ids],device=device,dtype=torch.float32)
        return model(batch)+torch.tensor([base[i] for i in ids],device=device,dtype=torch.float32)[:,None]
    def evaluate(ids):
        model.eval();values=[]
        with torch.inference_mode():
            for start in range(0,len(ids),micro):values.extend(forward(ids[start:start+micro]).squeeze(-1).cpu().tolist())
        return values
    if inner is not None:best=float(np.mean(error([data.by_id[i]['label'] for i in va],evaluate(va))))
    actual=0;epochs=min(30,int(request['epochs']))
    for epoch in range(epochs):
        guard();model.train();order=tr.copy();random.shuffle(order);optimizer.zero_grad(set_to_none=True)
        for i in range(0,len(order),micro):
            if i%(micro*64)==0:guard()
            ids=order[i:i+micro];raw=forward(ids);labels=torch.tensor([data.by_id[id]['label'] for id in ids],device=device,dtype=torch.float32);loss=loss_interval(raw,labels,'huber').sum()/effective
            if not torch.isfinite(loss):raise RuntimeError('Nonfinite ablation loss')
            loss.backward()
            if ((i//micro)+1)%(effective//micro)==0 or i+micro>=len(order):nn.utils.clip_grad_norm_(model.parameters(),1.);optimizer.step();optimizer.zero_grad(set_to_none=True)
        actual=epoch+1;guard()
        if inner is not None:
            score=float(np.mean(error([data.by_id[id]['label'] for id in va],evaluate(va))))
            if score<best-1e-6:best=score;best_epoch=actual;stale=0;best_state={k:v.detach().cpu().clone() for k,v in model.state_dict().items()}
            else:stale+=1
        else:best_epoch=actual
        atomic_json(output/'progress.json',dict(epoch=actual,bestInnerMAE=best if math.isfinite(best) else None,seconds=spent+time.monotonic()-started))
        if inner is not None and stale>=6:break
    training_seconds=time.monotonic()-training_started
    if inner is not None:model.load_state_dict(best_state)
    predictions=evaluate(va);torch.save(model.cpu().state_dict(),output/'weights.pt')
    member=dict(format='total-residual-member/1',spec=model.spec,normalizer=norm,weights='weights.pt',weightsSha256=digest(output/'weights.pt'),teacher=teacher['model'],teacherSha256=teacher['sha256'],sourceSemantics=source_semantics(),seed=seed,coreHash=request['coreHash'],config=cfg)
    atomic_json(output/'member.json',member)
    value=dict(status='trial-complete',family=arm,outer=outer,inner=inner,seed=seed,epochs=actual,bestEpoch=best_epoch,seconds=spent+time.monotonic()-started,trainingSeconds=training_seconds,member=str(output/'member.json'),predictions=dict(zip(va,predictions)),teacherPredictions={id:base[id] for id in va},gpuPeakBytes=torch.cuda.max_memory_allocated() if device.type=='cuda' else 0,parameterCount=sum(p.numel() for p in model.parameters()),teacherCrossFit=True)
    if inner is not None:value['innerMAE']=float(np.mean(error([data.by_id[id]['label'] for id in va],predictions)))
    return value

def predict_member(path,event,physical,device='cpu'):
    path=Path(path).resolve();member=json.loads(path.read_text())
    weights=(path.parent/member['weights']).resolve();teacher=Path(member['teacher']).resolve()
    state=path.parents[2]
    if weights.parent!=path.parent or not teacher.is_relative_to(state/'studies'):raise ValueError('Experiment weight or teacher mismatch')
    record=tensors(event,physical);record['events']=note_events(event)
    # This pickle is generated locally by this study and checksum-verified.
    with teacher.open('rb') as stream:tree=pickle.load(stream)
    base=float(tree.predict(record['summary'][None,:])[0]);model=ResidualModel(**member['spec']).to(device);model.load_state_dict(torch.load(weights,map_location=device,weights_only=True));model.eval();batch=batch_records([record],member['normalizer'],device);batch['baseline']=torch.tensor([(base-9.5)/2],device=device,dtype=torch.float32)
    with torch.inference_mode():return base+float(model(batch).cpu().item())
