"""Accelerate the label-free rhythm calculation; retain the Python reference."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
import ctypes
from pathlib import Path
import numpy as np
_function=None

def evaluate(onsets,anchors,queries,include_last,phrase):
    global _function
    path=PROJECT_ROOT/'build/current/libanalyzer-rhythm.so'
    if not path.exists():return None
    if _function is None:
        library=ctypes.CDLL(str(path));_function=library.arcaea_risk_rhythm
        floating=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        _function.argtypes=[floating,ctypes.c_int64,floating,ctypes.c_int64,floating,ctypes.c_int64,ctypes.c_int,ctypes.c_int,floating]
        _function.restype=ctypes.c_int;_function._library=library
    onsets=np.ascontiguousarray(onsets,dtype=np.float64);anchors=np.ascontiguousarray(anchors,dtype=np.float64);queries=np.ascontiguousarray(queries,dtype=np.float64)
    if onsets.ndim!=1 or anchors.ndim!=2 or anchors.shape[1]!=3 or queries.ndim!=1:raise ValueError('Invalid rhythm dimensions')
    result=np.empty((len(queries),2))
    status=_function(onsets,len(onsets),anchors,len(anchors),queries,len(queries),int(include_last),int(phrase),result)
    if status:raise ValueError('Invalid rhythm input: '+str(status))
    return result
