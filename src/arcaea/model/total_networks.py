"""Scalar total-score candidates; these are not semantic eight-axis heads."""
import math
import torch
from torch import nn
from torch.nn import functional as F
from arcaea.model.networks import TCN,masked_pool

FAMILIES=('resnet','batchensemble','tcn','hybrid')

class Block(nn.Module):
    def __init__(self,width,dropout):
        super().__init__();self.layers=nn.Sequential(nn.LayerNorm(width),nn.Linear(width,width),nn.GELU(),nn.Dropout(dropout),nn.Linear(width,width))
    def forward(self,x):return x+self.layers(x)

class EnsembleLinear(nn.Module):
    def __init__(self,inputs,outputs,members=4):
        super().__init__();self.weight=nn.Parameter(torch.empty(inputs,outputs));nn.init.kaiming_uniform_(self.weight,a=math.sqrt(5))
        self.r=nn.Parameter(torch.empty(members,inputs).bernoulli_(.5).mul_(2).sub_(1));self.s=nn.Parameter(torch.ones(members,outputs));self.bias=nn.Parameter(torch.zeros(members,outputs))
    def forward(self,x):return torch.matmul(x*self.r,self.weight)*self.s+self.bias

class LocalEvents(nn.Module):
    def __init__(self,event_dim,width):
        super().__init__();self.project=nn.Linear(event_dim,width)
        layer=nn.TransformerEncoderLayer(width,4,width*2,dropout=0,activation='gelu',batch_first=True)
        self.attention=nn.TransformerEncoder(layer,2,enable_nested_tensor=False);self.recurrent=nn.GRU(width*2,width,batch_first=True)
        self.decoder=nn.Linear(width,event_dim);self.out_dim=width*2
    def forward(self,batch,reconstruct=False):
        source,mask=batch['events'],batch['event_mask'];b,n,_=source.shape;extra=(-n)%128
        x=F.pad(self.project(source),(0,0,0,extra));valid=F.pad(mask,(0,extra));chunks=x.shape[1]//128
        flat=x.reshape(-1,128,x.shape[-1]);m=valid.reshape(-1,128);nonempty=m.any(-1)
        encoded=torch.zeros_like(flat)
        if nonempty.any():encoded[nonempty]=self.attention(flat[nonempty],src_key_padding_mask=~m[nonempty])
        if reconstruct:return self.decoder(encoded.reshape(b,-1,encoded.shape[-1])[:,:n])
        pooled=masked_pool(encoded.transpose(1,2),m).reshape(b,chunks,-1);chunk_mask=m.any(-1).reshape(b,chunks)
        packed=nn.utils.rnn.pack_padded_sequence(pooled,chunk_mask.sum(-1).clamp_min(1).cpu(),batch_first=True,enforce_sorted=False)
        output,_=self.recurrent(packed);output,_=nn.utils.rnn.pad_packed_sequence(output,batch_first=True,total_length=chunks)
        return masked_pool(output.transpose(1,2),chunk_mask)

class TotalDifficultyModel(nn.Module):
    def __init__(self,family,summary_dim,measurement_dim,event_dim,width=64,sequence_width=32,depth=2,dropout=.1):
        super().__init__()
        if family not in FAMILIES:raise ValueError('Unknown total architecture')
        self.spec=dict(family=family,summary_dim=summary_dim,measurement_dim=measurement_dim,event_dim=event_dim,width=width,sequence_width=sequence_width,depth=depth,dropout=dropout)
        self.family=family
        if family=='batchensemble':
            self.layers=nn.ModuleList([EnsembleLinear(summary_dim,width)]+[EnsembleLinear(width,width) for _ in range(depth)])
            self.dropout=nn.Dropout(dropout);self.head=EnsembleLinear(width,1)
        else:
            self.summary=nn.Sequential(nn.Linear(summary_dim,width),nn.GELU(),*[Block(width,dropout) for _ in range(depth)])
            self.tcn=TCN(measurement_dim,sequence_width) if family in ('tcn','hybrid') else None
            self.event=LocalEvents(event_dim,sequence_width) if family=='hybrid' else None
            dimensions=width+(self.tcn.out_dim if self.tcn else 0)+(self.event.out_dim if self.event else 0)
            self.head=nn.Sequential(nn.Linear(dimensions,width),nn.GELU(),nn.Dropout(dropout),nn.Linear(width,1))
        self.offset=nn.Parameter(torch.tensor(9.5))
    def forward(self,batch):
        if self.family=='batchensemble':
            x=batch['summary'][:,None,:]
            for layer in self.layers:x=self.dropout(F.gelu(layer(x)))
            return self.head(x).squeeze(-1)+self.offset
        parts=[self.summary(batch['summary'])]
        if self.tcn is not None:parts.append(self.tcn(batch))
        if self.event is not None:parts.append(self.event(batch))
        return self.head(torch.cat(parts,-1))+self.offset
