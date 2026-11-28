"""Summary residual control versus within-training-song gap supervision."""
from __future__ import annotations
import hashlib, pickle, random, time
from arcaea.common import json_codec as json
from pathlib import Path
import numpy as np
import torch
from torch import nn
from arcaea.common.runtime import initialize,guard_resources,atomic_json,digest
from arcaea.model.experiments import ResidualModel,TEACHER,source_semantics as teacher_source_semantics
from arcaea.model.total_training import Inputs,partition,standardize,batch_records,loss_interval,error

RANK={'past':0,'present':1,'future':2,'beyond':3,'eternal':4,'inscribed':5}
def pairs(rows,mode='primary'):
    groups={}
    for r in rows:groups.setdefault(r.get('song',r['id'].rsplit(':',1)[0]),[]).append(r)
    out=[]
    for song,items in sorted(groups.items()):
        primary=sorted([r for r in items if r['primary']],key=lambda r:(RANK.get(r['id'].rsplit(':',1)[1],99),r['id']))
        out.extend((a['id'],b['id']) for i,a in enumerate(primary) for b in primary[i+1:])
        if mode=='prs':
            for a in items:
                if a['id'].endswith(':present'):
                    out.extend((a['id'],b['id']) for b in primary if b['id'].endswith(':future'))
    return out

def bounds(label):return (7.,8.) if 7<=label<8 else (label,label)
def gap_bounds(left,right):
    a,b=bounds(left);c,d=bounds(right);return c-b,d-a
def pair_loss(left,right,lower,upper):
    delta=right-left;return (delta-torch.clamp(delta,min=lower,max=upper)).abs().mean()

def teacher(data,tr,va,folder):
    signature=hashlib.sha256(json.dumps(dict(source=teacher_source_semantics(),dataset=data.manifest['datasetSha256'],train=tr,valid=va,teacher=TEACHER),sort_keys=True).encode()).hexdigest()
    path=Path(folder)/(signature+'.json')
    if not path.exists():raise ValueError('Required frozen, cross-fitted teacher cache missing: '+signature)
    value=json.loads(path.read_text())
    if value['train']!=tr or value['valid']!=va:raise ValueError('Frozen teacher cache mismatch')
    for row in value['crossFitAudit']:
        if set(row['trainGroups'])&set(row['heldGroups']):raise ValueError('Teacher leakage')
    with open(value['model'],'rb') as stream:model=pickle.load(stream)
    return value,model

def fit(data,outer,inner,mode,weight,seed,epochs,folder,deadline):
    started=time.monotonic();device=initialize(seed,'cuda');torch.cuda.reset_peak_memory_stats();free,total=torch.cuda.mem_get_info()
    if free<2*1024**3:raise RuntimeError('Less than 2 GiB free GPU memory')
    torch.cuda.set_per_process_memory_fraction(min(3*1024**3,free-1024**3)/total)
    tr,va=partition([r for r in data.rows if r['primary']],outer,inner)
    t,tree=teacher(data,tr,va,folder);base=t['predictions'].copy();norm=standardize(data,tr,('summary',))
    allowed={data.by_id[i]['group'] for i in tr};pair_rows=[r for r in data.rows if r['group'] in allowed and (r['primary'] or (mode=='prs' and r['id'].endswith(':present')))]
    links=pairs(pair_rows,mode);aux=sorted({i for p in links for i in p}-set(tr))
    if aux:base.update(zip(aux,map(float,tree.predict(np.stack([data.get(i,['summary'])['summary'] for i in aux])))))
    if {data.by_id[i]['group'] for p in links for i in p}&{data.by_id[i]['group'] for i in va}:raise ValueError('Gap pair leakage')
    model=ResidualModel('summary',32,.1).to(device);optimizer=torch.optim.AdamW(model.parameters(),lr=.0003,weight_decay=.01)
    best=float('inf');best_epoch=0;state={k:v.detach().cpu().clone() for k,v in model.state_dict().items()};stale=0
    def guard():
        guard_resources()
        if time.time()>deadline or time.monotonic()-started>180:raise TimeoutError('Gap fit/study budget exceeded')
    def forward(ids):
        batch=batch_records([data.get(i,['summary']) for i in ids],norm,device);b=torch.tensor([base[i] for i in ids],device=device,dtype=torch.float32)
        batch['baseline']=torch.tensor([(base[i]-9.5)/2 for i in ids],device=device,dtype=torch.float32);return model(batch).squeeze(-1)+b
    def evaluate():
        model.eval();values=[]
        with torch.inference_mode():
            for j in range(0,len(va),8):values.extend(forward(va[j:j+8]).cpu().tolist())
        return values
    if inner is not None:best=float(np.mean(error([data.by_id[i]['label'] for i in va],evaluate())))
    for epoch in range(min(30,epochs)):
        guard();model.train();order=tr.copy();random.shuffle(order);optimizer.zero_grad(set_to_none=True)
        link_order=links.copy();random.Random(seed+epoch*101).shuffle(link_order);cursor=0
        for j in range(0,len(order),8):
            ids=order[j:j+8];pred=forward(ids);labels=torch.tensor([data.by_id[i]['label'] for i in ids],device=device,dtype=torch.float32)
            loss=loss_interval(pred[:,None],labels,'huber').sum()/16
            if weight and link_order:
                chosen=[link_order[(cursor+k)%len(link_order)] for k in range(min(8,len(link_order)))];cursor+=len(chosen)
                left=[p[0] for p in chosen];right=[p[1] for p in chosen];limits=[gap_bounds(data.by_id[a]['label'],data.by_id[b]['label']) for a,b in chosen]
                lo=torch.tensor([p[0] for p in limits],device=device);hi=torch.tensor([p[1] for p in limits],device=device)
                loss=loss+weight*pair_loss(forward(left),forward(right),lo,hi)/2
            if not torch.isfinite(loss):raise RuntimeError('Nonfinite gap loss')
            loss.backward()
            if (j//8+1)%2==0 or j+8>=len(order):nn.utils.clip_grad_norm_(model.parameters(),1.);optimizer.step();optimizer.zero_grad(set_to_none=True)
        if inner is not None:
            score=float(np.mean(error([data.by_id[i]['label'] for i in va],evaluate())))
            if score<best-1e-6:best=score;best_epoch=epoch+1;stale=0;state={k:v.detach().cpu().clone() for k,v in model.state_dict().items()}
            else:stale+=1
            if stale>=6:break
        else:best_epoch=epoch+1
    if inner is not None:model.load_state_dict(state)
    values=evaluate();guard()
    return dict(outer=outer,inner=inner,mode=mode,weight=weight,seed=seed,bestEpoch=best_epoch,innerMAE=best if inner is not None else None,
                predictions=dict(zip(va,values)),trainingGroups=sorted(allowed),validationGroups=sorted({data.by_id[i]['group'] for i in va}),pairCount=len(links),auxiliaryCharts=len(aux),
                trainingSeconds=time.monotonic()-started,gpuPeakBytes=torch.cuda.max_memory_allocated())
