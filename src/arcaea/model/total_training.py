"""Bounded scalar regression jobs. All split decisions are manifest driven."""
from __future__ import annotations
import hashlib, math, os, random, shutil, time
from arcaea.common import json_codec as json
from pathlib import Path
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from arcaea.common.runtime import atomic_json,digest,guard_resources,initialize
from arcaea.model.total_networks import TotalDifficultyModel
from arcaea.model.total_encoding import VERSION,AXES,PARTS
from arcaea.model.linear import fit as linear_fit


def needed(family):return ('summary',) if family in ('resnet','batchensemble','linear','boosting') else ('summary','measurements') if family=='tcn' else ('summary','measurements','events')

class Inputs:
    def __init__(self,path):
        self.path=Path(path).resolve();self.manifest=json.loads(self.path.read_text());self.rows=self.manifest['rows'];self.by_id={r['id']:r for r in self.rows};self.cache={}
        if self.manifest['featureVersion']!=VERSION:raise ValueError('Input feature version mismatch')
    def get(self,id,keys):
        record=self.cache.setdefault(id,{})
        missing=[k for k in keys if k not in record]
        if missing:
            path=(self.path.parent/self.by_id[id]['tensor']).resolve()
            if not path.is_relative_to(self.path.parent):raise ValueError('Tensor escaped dataset')
            with np.load(path,allow_pickle=False) as data:
                for k in missing:record[k]=data[k]
        return {k:record[k] for k in keys}


def partition(rows,outer,inner=None):
    tr=[r for r in rows if (outer==-1 or r['outer']!=outer) and (inner is None or r['inner']!=inner)]
    va=[r for r in rows if r['primary'] and ((outer==-1 or r['outer']!=outer) and r['inner']==inner if inner is not None else outer!=-1 and r['outer']==outer)]
    if {r['group'] for r in tr}&{r['group'] for r in va}:raise ValueError('Song group leakage')
    return [r['id'] for r in tr],[r['id'] for r in va]


def standardize(data,ids,keys):
    state={}
    for key in keys:
        count=0;total=squares=None
        for id in ids:
            value=data.get(id,[key])[key];x=value[None,:] if key=='summary' else value.T if key=='measurements' else value
            if total is None:total=np.zeros(x.shape[1]);squares=np.zeros(x.shape[1])
            count+=len(x);total+=x.sum(0,dtype=np.float64);squares+=(x.astype(np.float64)**2).sum(0)
        mean=total/count;scale=np.sqrt(np.maximum(0,squares/count-mean**2));scale[scale<1e-5]=1
        state[key]=dict(mean=mean.tolist(),scale=scale.tolist())
    return state


def batch_records(records,state,device):
    output={}
    for key in state:
        mean=np.asarray(state[key]['mean'],np.float32);scale=np.asarray(state[key]['scale'],np.float32)
        arrays=[((r[key].T-mean)/scale).T if key=='measurements' else (r[key]-mean)/scale for r in records]
        if key=='summary':output[key]=torch.as_tensor(np.stack(arrays),device=device);continue
        n=max(x.shape[1] if key=='measurements' else len(x) for x in arrays);width=len(mean)
        values=np.zeros((len(arrays),width,n) if key=='measurements' else (len(arrays),n,width),np.float32);mask=np.zeros((len(arrays),n),bool)
        for i,x in enumerate(arrays):
            size=x.shape[1] if key=='measurements' else len(x);mask[i,:size]=True
            if key=='measurements':values[i,:,:size]=x
            else:values[i,:size]=x
        output[key]=torch.as_tensor(values,device=device);output['measurement_mask' if key=='measurements' else 'event_mask']=torch.as_tensor(mask,device=device)
    return output


def loss_interval(pred,labels,kind='huber'):
    lower=torch.where((labels>=7)&(labels<8),7.,labels);upper=torch.where((labels>=7)&(labels<8),8.,labels)
    residual=pred-torch.minimum(torch.maximum(pred,lower[:,None]),upper[:,None])
    if kind=='mae':return residual.abs().mean(-1)
    return F.huber_loss(residual,torch.zeros_like(residual),delta=.15,reduction='none').mean(-1)/.15


def error(labels,pred):
    labels=np.asarray(labels);pred=np.maximum(7.,np.asarray(pred));lower=np.where((labels>=7)&(labels<8),7.,labels);upper=np.where((labels>=7)&(labels<8),8.,labels)
    return abs(pred-np.clip(pred,lower,upper))


def linear_columns(summary):
    # Exactly the frozen native 22 terms, with train-only scale.
    names=['burst','aim','endurance.short','endurance.long','arc.movement','arc.turn','coordination.cross','coordination.triangle','coordination.reach','coordination.layers','coordination.rhythm','coordination.motion','coordination.stability','reading.slow','reading.sv','reading.occlusion','rhythm.pattern','rhythm.metrical','multi.onsets','multi.holding','multi.motion','multi.anchored']
    indices=[AXES.index(n) if n in AXES else 9+PARTS.index(n) for n in names]
    return np.asarray(summary)[...,indices]


def make_baseline(data,ids,ridge=.001):
    ids=[i for i in ids if data.by_id[i]['primary']];x=linear_columns(np.stack([data.get(i,['summary'])['summary'] for i in ids]));reference=np.maximum(x.max(0),1e-6)
    result=linear_fit(np.c_[np.ones(len(x)),x/reference],[data.by_id[i]['label'] for i in ids],ridge)
    return dict(reference=reference.tolist(),parameters=result['parameters'])


def baseline_values(data,ids,baseline):
    if baseline is None:return np.zeros(len(ids),np.float32)
    x=linear_columns(np.stack([data.get(i,['summary'])['summary'] for i in ids]));return (np.c_[np.ones(len(ids)),x/np.asarray(baseline['reference'])]@np.asarray(baseline['parameters'])).astype(np.float32)


def train_total(request,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    if request.get('phase')=='assemble':return assemble(request,output)
    manifest=Path(request['dataset']).resolve();state=Path(request['state']).resolve()
    if not manifest.is_relative_to(state/'studies'):raise ValueError('Dataset outside managed studies')
    from arcaea.model.total_inference import source_semantics
    data=Inputs(manifest);cfg=request['config'];family=cfg['family'];outer=int(request.get('outer',-1));inner=request.get('inner');seed=int(request.get('seed',17))
    tr,va=partition(data.rows,outer,inner)
    if not tr:raise ValueError('Empty training partition')
    if cfg.get('aux_weight',.25)==0:tr=[i for i in tr if data.by_id[i]['primary']]
    keys=needed(family);norm=standardize(data,tr,keys)
    if family in ('linear','boosting'):
        result=classical(data,tr,va,cfg,output,inner is not None);result.update(outer=outer,inner=inner,seed=seed,epochs=1);return result
    device=initialize(seed,request.get('device','cuda'))
    if device.type=='cuda':
        free,total=torch.cuda.mem_get_info()
        if free<2*1024**3:raise RuntimeError('Insufficient GPU headroom')
        torch.cuda.set_per_process_memory_fraction(min(3*1024**3,free-1024**3)/total)
    spec=dict(family=family,summary_dim=data.rows[0]['shapes']['summary'][0],measurement_dim=12,event_dim=73,width=int(cfg['width']),sequence_width=int(cfg['sequence_width']),depth=int(cfg['depth']),dropout=float(cfg['dropout']))
    model=TotalDifficultyModel(**spec).to(device)
    if sum(p.numel() for p in model.parameters())>1_000_000:raise ValueError('Model parameter cap exceeded')
    baseline=make_baseline(data,tr) if cfg['head']=='residual' else None
    with torch.no_grad():model.offset.fill_(0. if baseline else float(np.median([data.by_id[i]['label'] for i in tr if data.by_id[i]['primary']])))
    optimizer=torch.optim.AdamW(model.parameters(),lr=cfg['lr'],weight_decay=cfg['weight_decay'])
    baseline_cache=dict(zip(tr+va,baseline_values(data,tr+va,baseline)))
    micro=int(request.get('micro_batch',4 if family in ('resnet','batchensemble') else 1));effective=16
    if micro not in (1,2,4,8,16):raise ValueError('Unsupported microbatch')
    started=time.monotonic();previous_seconds=float(request.get('spent_seconds',0.));epoch_start=0;best=float('inf');stale=0;best_epoch=0;best_state=None;pretrained=False
    checkpoint=Path(request['resume']) if request.get('resume') else None
    signature=hashlib.sha256(json.dumps(dict(source=source_semantics(),dataset=data.manifest['datasetSha256'],config=cfg,outer=outer,inner=inner,seed=seed,train=tr),sort_keys=True).encode()).hexdigest()
    if checkpoint:
        checkpoint=checkpoint.resolve()
        if not checkpoint.is_relative_to(state/'jobs'):raise ValueError('Checkpoint outside managed jobs')
        saved=torch.load(checkpoint,map_location='cpu',weights_only=True)
        if saved['signature']!=signature:raise ValueError('Resume partition/config mismatch')
        model.load_state_dict(saved['model']);optimizer.load_state_dict(saved['optimizer']);epoch_start=saved['epoch'];previous_seconds+=saved['seconds'];best=saved['best'];best_epoch=saved['best_epoch'];stale=saved['stale'];best_state=saved['best_model'];pretrained=saved['pretrained']
        random.setstate(saved['python_rng']);np.random.set_state((saved['numpy_rng'][0],np.array(saved['numpy_rng'][1],dtype=np.uint32),*saved['numpy_rng'][2:]));torch.set_rng_state(saved['torch_rng'])
        if device.type=='cuda':torch.cuda.set_rng_state_all(saved['cuda_rng'])
    def guard():
        guard_resources()
        if previous_seconds+time.monotonic()-started>480:raise TimeoutError('Cumulative fit budget exceeded')
        if time.time()>request.get('deadline',float('inf')):raise TimeoutError('Study deadline reached')
    def forward(ids):
        batch=batch_records([data.get(i,keys) for i in ids],norm,device);raw=model(batch)
        raw=raw+torch.as_tensor([baseline_cache[i] for i in ids],device=device)[:,None]
        return raw,batch
    def evaluate(ids):
        model.eval();predictions=[]
        with torch.inference_mode():
            for i in range(0,len(ids),micro):
                subset=ids[i:i+micro];raw,_=forward(subset);predictions.extend(raw.mean(-1).cpu().tolist())
        return predictions
    if cfg.get('pretrain') and family=='hybrid' and not pretrained:
        ssl=torch.optim.AdamW(model.event.parameters(),lr=.001,weight_decay=.01);generator=random.Random(seed+1000)
        for _ in range(20):
            guard();model.train();order=tr.copy();generator.shuffle(order)
            for i in range(0,len(order),micro):
                if i%(micro*64)==0:guard()
                if previous_seconds+time.monotonic()-started>480 or time.time()>request.get('deadline',float('inf')):raise TimeoutError('Cumulative fit/study deadline')
                subset=order[i:i+micro];batch=batch_records([data.get(id,keys) for id in subset],norm,device);target=batch['events'].clone()
                mask=(torch.rand(target.shape[:2],device=device)<.15)&batch['event_mask'];batch['events']=target.masked_fill(mask[:,:,None],0)
                reconstruction=model.event(batch,reconstruct=True)
                if mask.any():
                    loss=F.huber_loss(reconstruction[mask],target[mask],delta=1.);ssl.zero_grad(set_to_none=True);loss.backward();nn.utils.clip_grad_norm_(model.event.parameters(),1.);ssl.step()
            guard()
        pretrained=True
    epochs=min(100,int(request.get('epochs',30)));generator=random
    for epoch in range(epoch_start,epochs):
        guard();model.train();order=tr.copy();generator.shuffle(order);optimizer.zero_grad(set_to_none=True)
        for i in range(0,len(order),micro):
            if i%(micro*64)==0:guard()
            if previous_seconds+time.monotonic()-started>480 or time.time()>request.get('deadline',float('inf')):raise TimeoutError('Cumulative fit/study deadline')
            subset=order[i:i+micro];raw,_=forward(subset);labels=torch.as_tensor([data.by_id[id]['label'] for id in subset],device=device,dtype=raw.dtype)
            weights=torch.as_tensor([1. if data.by_id[id]['primary'] else cfg['aux_weight'] for id in subset],device=device)
            loss=(loss_interval(raw,labels,cfg['loss'])*weights).sum()/effective
            if not torch.isfinite(loss):raise RuntimeError('Nonfinite total training loss')
            loss.backward()
            if ((i//micro)+1)%(max(1,effective//micro))==0 or i+micro>=len(order):nn.utils.clip_grad_norm_(model.parameters(),1.);optimizer.step();optimizer.zero_grad(set_to_none=True)
        guard()
        if inner is not None:
            predictions=evaluate(va);score=float(np.mean(error([data.by_id[id]['label'] for id in va],predictions)))
            if score<best-1e-6:best=score;best_epoch=epoch+1;stale=0;best_state={k:v.detach().cpu().clone() for k,v in model.state_dict().items()}
            else:stale+=1
        else:best_epoch=epoch+1
        epoch_start=epoch+1
        atomic_json(output/'progress.json',dict(epoch=epoch_start,bestInnerMAE=best if math.isfinite(best) else None,seconds=previous_seconds+time.monotonic()-started))
        if inner is not None and stale>=10:break
    rng=np.random.get_state()
    payload=dict(signature=signature,model={k:v.detach().cpu() for k,v in model.state_dict().items()},optimizer=optimizer.state_dict(),epoch=epoch_start,best=best,best_epoch=best_epoch,stale=stale,best_model=best_state,seconds=previous_seconds+time.monotonic()-started,pretrained=pretrained,python_rng=random.getstate(),numpy_rng=(rng[0],rng[1].tolist(),*rng[2:]),torch_rng=torch.get_rng_state(),cuda_rng=torch.cuda.get_rng_state_all() if device.type=='cuda' else [])
    torch.save(payload,output/'checkpoint.pt')
    if best_state is not None:model.load_state_dict(best_state)
    torch.save(model.cpu().state_dict(),output/'weights.pt');model.to(device)
    predictions=evaluate(va) if va else []
    member=dict(spec=spec,normalizer=norm,baseline=baseline,weights='weights.pt',weightsSha256=digest(output/'weights.pt'),config=cfg,seed=seed)
    atomic_json(output/'member.json',member)
    result=dict(status='trial-complete',objective='total-regression',family=family,outer=outer,inner=inner,seed=seed,epochs=epoch_start,bestEpoch=best_epoch,seconds=payload['seconds'],checkpoint=str(output/'checkpoint.pt'),member=str(output/'member.json'),predictions=dict(zip(va,predictions)),trainGroupsSha256=hashlib.sha256(json.dumps(sorted({data.by_id[i]['group'] for i in tr})).encode()).hexdigest(),gpuPeakBytes=torch.cuda.max_memory_allocated() if device.type=='cuda' else 0)
    if inner is not None:result['innerMAE']=float(np.mean(error([data.by_id[i]['label'] for i in va],predictions)))
    return result


def classical(data,tr,va,cfg,output,report_validation=True):
    family=cfg['family'];primary=[i for i in tr if data.by_id[i]['primary']]
    if family=='linear':
        baseline=make_baseline(data,primary,cfg.get('ridge',0));pred=baseline_values(data,va,baseline)
    else:
        from sklearn.ensemble import HistGradientBoostingRegressor
        x=np.stack([data.get(i,['summary'])['summary'] for i in primary]);y=np.asarray([data.by_id[i]['label'] for i in primary]);lower=np.where((y>=7)&(y<8),7,y);upper=np.where((y>=7)&(y<8),8,y);target=upper.copy()
        for _ in range(3):
            model=HistGradientBoostingRegressor(max_iter=200,learning_rate=cfg.get('lr',.1),max_leaf_nodes=cfg.get('leaves',15),l2_regularization=cfg.get('l2',1.),early_stopping=False,random_state=17).fit(x,target)
            target=np.clip(model.predict(x),lower,upper)
        pred=model.predict(np.stack([data.get(i,['summary'])['summary'] for i in va]))
    result=dict(status='trial-complete',objective='total-regression',family=family,predictions=dict(zip(va,[float(x) for x in pred])),bestEpoch=1)
    if va and report_validation:result['innerMAE']=float(np.mean(error([data.by_id[i]['label'] for i in va],pred)))
    return result


def assemble(request,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    state=Path(request['state']).resolve();members=[]
    for i,item in enumerate(request['members']):
        path=Path(item['member']).resolve()
        if not path.is_relative_to(state/'jobs'):raise ValueError('Member outside managed storage')
        value=json.loads(path.read_text());weights=(path.parent/value['weights']).resolve()
        if weights.parent!=path.parent:raise ValueError('Member weights escaped candidate directory')
        destination=output/f'member-{i}.pt';shutil.copyfile(weights,destination);value['weights']=destination.name;value['mixtureWeight']=item['weight'];members.append(value)
    if not members or not math.isclose(sum(m['mixtureWeight'] for m in members),1.,abs_tol=1e-8):raise ValueError('Invalid mixture weights')
    from arcaea.model.total_inference import source_semantics
    manifest=dict(modelSourceSemantics=source_semantics(),format='arcaea-total-candidate/1',modelRole='total-difficulty',featureVersion=VERSION,measurementCoreHash=request['coreHash'],datasetSha256=request['datasetSha256'],encoderSourceHash=request['encoderSourceHash'],members=members,publicationEligible=False,scaleCalibrated=False,labelPolicy='7.x interval [7,8]; 8+ recorded constants',evaluation=request.get('evaluation',{}))
    atomic_json(output/'manifest.json',manifest);return dict(status='total-candidate',manifest=str(output/'manifest.json'),publicationEligible=False)
