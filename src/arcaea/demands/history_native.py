"""Fast evaluation of the same label-free fatigue ODE; Python retains its reference."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
import ctypes,os
from pathlib import Path
import numpy as np
_function=None

def integrate(power,edges,reference,threshold,loading,recovery,fresh,exponent=2,driver='excess-power'):
    global _function
    path=Path(os.environ.get('ARCAEA_RISK_HISTORY_LIBRARY',str(PROJECT_ROOT/'build/current/libanalyzer-history.so')))
    if not path.exists():return None
    if _function is None:
        library=ctypes.CDLL(str(path));_function=library.arcaea_risk_history
        floating=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        _function.argtypes=[floating,floating,ctypes.c_int64]+[ctypes.c_double]*6+[ctypes.c_int,floating]
        _function.restype=ctypes.c_int;_function._library=library
    values=np.ascontiguousarray(power,dtype=np.float64);edges=np.ascontiguousarray(edges,dtype=np.float64)
    if values.ndim!=2 or values.shape[1]!=2 or edges.shape!=(len(values)+1,):raise ValueError('Invalid fatigue array dimensions')
    result=np.empty_like(values)
    if driver not in ('excess-power','excess-fraction','saturating-power'):raise ValueError('Unknown fatigue driver')
    status=_function(values,edges,len(values),reference,threshold,loading,recovery,fresh,exponent,('excess-power','excess-fraction','saturating-power').index(driver),result)
    if status:raise ValueError('Invalid fatigue integration input: '+str(status))
    return result
