"""Optional single-threaded native evaluator; preserves the Python fit policy."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
import ctypes
from pathlib import Path
import numpy as np

LIBRARY=PROJECT_ROOT/'build/current/libanalyzer-local-fit.so'


class PackedForward:
    def __init__(self,encoded):
        self.library=ctypes.CDLL(str(LIBRARY));self.charts=len(encoded)
        floating=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        integer=np.ctypeslib.ndpointer(dtype=np.int64,flags='C_CONTIGUOUS')
        self.function=self.library.arcaea_local_forward
        self.function.argtypes=[floating,floating,floating,integer,integer,floating,ctypes.c_int64,ctypes.c_int64,floating,ctypes.c_int,floating,floating]
        self.function.restype=ctypes.c_int
        xs=[];ds=[];rs=[];offsets=[0];owners=[];weights=[]
        for i,chart in enumerate(encoded):
            for x,d,r in chart:
                x=np.asarray(x);d=np.asarray(d);r=np.asarray(r)
                if x.shape!=(len(d),8) or r.shape!=x.shape or not np.isfinite(x).all() or not np.isfinite(d).all() or not np.isfinite(r).all() or (x<0).any() or (d<0).any() or (r<0).any():raise ValueError('Invalid packed local input')
                active=d>0;xs.append(x[active]);ds.append(d[active]);rs.append(r[active]);offsets.append(offsets[-1]+int(active.sum()));owners.append(i);weights.append(1/len(chart))
        self.x=np.ascontiguousarray(np.concatenate(xs) if xs else np.empty((0,8)),dtype=np.float64)
        self.d=np.ascontiguousarray(np.concatenate(ds) if ds else np.empty(0),dtype=np.float64)
        self.r=np.ascontiguousarray(np.concatenate(rs) if rs else np.empty((0,8)),dtype=np.float64)
        self.offsets=np.ascontiguousarray(offsets,dtype=np.int64);self.owners=np.ascontiguousarray(owners,dtype=np.int64);self.weights=np.ascontiguousarray(weights,dtype=np.float64)

    def __call__(self,parameters,exponent=1,gradient=False):
        pars=np.ascontiguousarray(parameters,dtype=np.float64)
        if pars.shape!=(9,) or not np.isfinite(pars).all() or (pars[1:]<0).any() or exponent not in (1,4):raise ValueError('Invalid local parameters')
        outputs=np.empty(self.charts);jac=np.empty((self.charts,9))
        status=self.function(self.x,self.d,self.r,self.offsets,self.owners,self.weights,len(self.owners),self.charts,pars,exponent,outputs,jac)
        if status:raise RuntimeError(f'Native local evaluator failed: {status}')
        return (outputs,jac) if gradient else outputs
