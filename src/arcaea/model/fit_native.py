"""Single-threaded analytic Jacobian for the explicit cumulative-risk converter."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
import ctypes,os
from pathlib import Path
import numpy as np

class RiskForward:
    def __init__(self,charts,aggregation='sum',coupling='risk-mixture',density_curvature='linear',combination='local-compound',cognitive_curvature='shared',curvature_mode='shared',mechanism_response='power',exposure_normalization_power=0.,multi_response='power',finite_slope_axes=()):
        if aggregation not in ('sum','exposure-mean'):raise ValueError('Unknown risk aggregation')
        if coupling not in ('risk-mixture','local-load'):raise ValueError('Unknown fatigue coupling')
        if density_curvature not in ('linear','shared','independent'):raise ValueError('Unknown density curvature')
        if combination not in ('local-compound','separate-mechanisms'):raise ValueError('Unknown risk combination')
        if cognitive_curvature not in ('shared','linear'):raise ValueError('Unknown cognitive curvature')
        if curvature_mode not in ('shared','per-axis') or (curvature_mode=='per-axis' and cognitive_curvature!='shared'):raise ValueError('Unknown or conflicting mechanism curvature')
        if mechanism_response not in ('power','anchored-hinge','shifted-power','linear-tail-power','anchor-spline'):raise ValueError('Unknown mechanism response')
        if mechanism_response!='power' and (curvature_mode!='per-axis' or density_curvature!='linear'):raise ValueError('Anchored response requires per-axis shapes and linear density')
        if not np.isfinite(exposure_normalization_power) or not 0<=exposure_normalization_power<=1 or (exposure_normalization_power and aggregation!='sum'):raise ValueError('Invalid exposure normalization power')
        if multi_response not in ('power','presence-severity') or (multi_response!='power' and (mechanism_response!='power' or curvature_mode!='per-axis')):raise ValueError('Invalid multi-finger cost response')
        independent_density=density_curvature=='independent'
        if independent_density and (curvature_mode!='per-axis' or mechanism_response!='power'):raise ValueError('Independent density requires per-axis power responses')
        from arcaea.common.runtime import AXES
        if len(set(finite_slope_axes))!=len(finite_slope_axes) or any(a not in AXES or a=='endurance' for a in finite_slope_axes):raise ValueError('Invalid finite-slope axes')
        if finite_slope_axes and (curvature_mode!='per-axis' or mechanism_response!='power' or multi_response!='power'):raise ValueError('Finite-slope axes require per-axis power responses')
        self.parameter_count=(34 if mechanism_response=='anchor-spline' else 20 if curvature_mode=='per-axis' else 14)+int(independent_density)
        self.exposure_mean=int(aggregation=='exposure-mean')+2*int(coupling=='local-load')+4*int(density_curvature=='shared')+8*int(combination=='separate-mechanisms')+16*int(cognitive_curvature=='linear')
        self.exposure_mean+=32*int(curvature_mode=='per-axis')
        self.exposure_mean+=64*int(mechanism_response=='anchored-hinge')+128*int(mechanism_response=='shifted-power')+256*int(mechanism_response=='linear-tail-power')+512*int(mechanism_response=='anchor-spline')+1024*int(multi_response=='presence-severity')+2048*int(independent_density)
        self.exposure_mean+=sum(1<<(12+AXES.index(a)) for a in finite_slope_axes)
        name='libanalyzer-fit.so'
        self.library=ctypes.CDLL(os.environ.get('ARCAEA_RISK_FIT_LIBRARY',str(PROJECT_ROOT/'build/current'/name)))
        self.function=self.library.arcaea_risk_forward
        floating=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        integer=np.ctypeslib.ndpointer(dtype=np.int64,flags='C_CONTIGUOUS')
        self.function.argtypes=[floating,floating,floating,floating,floating,floating,integer,ctypes.c_int64,ctypes.c_int,floating,floating,floating]
        self.function.restype=ctypes.c_int
        qs=[];bs=[];hs=[];es=[];cs=[];offsets=[0]
        for branches in charts:
            count=0
            raw_mass=sum(float(branch[3].sum()) for branch in branches)/max(1,len(branches))
            task_divisor=raw_mass**exposure_normalization_power if raw_mass>0 else 1.
            for branch in branches:
                q,b,h,e=branch[:4];control=branch[4] if len(branch)>4 else np.zeros_like(e)
                active=e.reshape(-1)>0
                qs.append(q.reshape((-1,8))[active]);bs.append(b.reshape(-1)[active]);hs.append(h.reshape(-1)[active]);es.append(e.reshape(-1)[active]/len(branches)/task_divisor);cs.append(control.reshape(-1)[active]/len(branches)/task_divisor);count+=int(active.sum())
            offsets.append(offsets[-1]+count)
        self.q=np.ascontiguousarray(np.concatenate(qs) if qs else np.empty((0,8)),dtype=np.float64)
        self.base=np.ascontiguousarray(np.concatenate(bs) if bs else np.empty(0),dtype=np.float64)
        self.history=np.ascontiguousarray(np.concatenate(hs) if hs else np.empty(0),dtype=np.float64)
        self.exposure=np.ascontiguousarray(np.concatenate(es) if es else np.empty(0),dtype=np.float64)
        self.control=np.ascontiguousarray(np.concatenate(cs) if cs else np.empty(0),dtype=np.float64)
        self.offsets=np.ascontiguousarray(offsets,dtype=np.int64);self.charts=len(charts)
        if any(not np.isfinite(v).all() or (v<0).any() for v in (self.q,self.base,self.history,self.exposure,self.control)) or np.any(self.control>self.exposure+1e-10):raise ValueError('Invalid risk pack')
        if np.any(self.q[:,1]!=0):raise ValueError('Endurance is a history interaction, not a direct mechanism column')
        self.log_q=np.zeros_like(self.q)
        if mechanism_response=='shifted-power':np.log1p(self.q,out=self.log_q)
        else:np.log(self.q,out=self.log_q,where=self.q>0)
        for axis in finite_slope_axes:
            k=AXES.index(axis);np.log1p(self.q[:,k],out=self.log_q[:,k])

    def __call__(self,parameters,gradient=False):
        pars=np.ascontiguousarray(parameters,dtype=np.float64)
        if pars.shape!=(self.parameter_count,):raise ValueError(f'Expected {self.parameter_count} risk-conversion parameters')
        outputs=np.empty(self.charts);jac=np.empty((self.charts,self.parameter_count))
        status=self.function(self.q,self.log_q,self.base,self.history,self.exposure,self.control,self.offsets,self.charts,self.exposure_mean,pars,outputs,jac)
        if status:raise RuntimeError(f'Native risk converter failed: {status}')
        return (outputs,jac) if gradient else outputs
