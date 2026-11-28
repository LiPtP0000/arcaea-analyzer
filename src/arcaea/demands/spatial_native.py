"""Fixed-count spatial predictability, with an independent Python reference."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
import ctypes,math
from collections import Counter
from pathlib import Path
import numpy as np
_function=None

def evaluate(tokens,queries,include_last=True,*,reference=False):
    tokens=np.asarray(tokens,dtype=float);queries=np.ascontiguousarray(queries,dtype=np.float64)
    if tokens.ndim!=2 or tokens.shape[1]!=5 or queries.ndim!=1 or not np.isfinite(tokens).all() or not np.isfinite(queries).all() or np.any(np.diff(tokens[:,0])<0) or np.any(tokens[:,1:]!=np.rint(tokens[:,1:])):raise ValueError('Invalid spatial symbols')
    times=np.ascontiguousarray(tokens[:,0],dtype=np.float64);codes=np.ascontiguousarray(tokens[:,1:],dtype=np.int64)
    if reference:
        result=np.zeros(len(queries))
        for i,query in enumerate(queries):
            hi=np.searchsorted(times,query,side='right' if include_last and i+1==len(queries) else 'left');window=codes[max(0,hi-32):hi]
            if len(window)<3:continue
            n=len(window)-1
            for channel in window.T:
                context=Counter(channel[:-1]);joint=Counter(zip(channel[:-1],channel[1:]))
                result[i]-=sum(count/n*math.log2(count/context[left]) for (left,right),count in joint.items())/4
        return result
    global _function
    if _function is None:
        library=ctypes.CDLL(str(PROJECT_ROOT/'build/current/libanalyzer-rhythm.so'))
        _function=library.arcaea_risk_spatial
        floating=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS');integer=np.ctypeslib.ndpointer(dtype=np.int64,flags='C_CONTIGUOUS')
        _function.argtypes=[floating,integer,ctypes.c_int64,floating,ctypes.c_int64,ctypes.c_int,floating];_function.restype=ctypes.c_int;_function._library=library
    result=np.empty(len(queries));status=_function(times,codes,len(times),queries,len(queries),int(include_last),result)
    if status:raise ValueError('Invalid spatial input: '+str(status))
    return result
