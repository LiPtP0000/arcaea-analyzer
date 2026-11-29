"""Deployment refit of P8D's selected fixed PWL/robust specification.

The objective and KKT checks are taken verbatim from the completed P8D pilot.
This module performs no feature extraction or experiment selection.
"""
import numpy as np
from scipy.optimize import minimize, Bounds, nnls
from arcaea.model import independent as ind

def objective(basis, spec, calibration=None):
    z = basis['z'][basis['train']]
    cm = basis['cm']
    weights = np.where(cm, 1., .05 * (calibration['gamma'] if calibration else 1.))
    weights = weights / weights.sum()
    ridge = np.r_[0., np.full(z.shape[1] - 1, .1 / len(z))]
    arc = basis['arc']
    def loss(p):
        residual = ind.target_residual(z @ p, basis['rows'], True)
        v, g = residual ** 2, 2 * residual
        if spec.get('loss', 'l2') != 'l2':
            delta = spec['delta']
            root = np.hypot(1., residual / delta)
            # Stable normalized rho with r^2 small-residual limit.
            robust = 2. * residual ** 2 / (root + 1.)
            derivative = 2. * residual / root
            use = cm if spec['loss'] == 'comm' else np.ones(len(cm), bool)
            v = np.where(use, robust, v)
            g = np.where(use, derivative, g)
        return float(weights @ v + ridge @ (p * p) + .02 * (arc @ p) ** 2), z.T @ (weights * g) + 2 * ridge * p + .04 * (arc @ p) * arc
    def con(p):
        mean = basis['cmat'] @ p
        return np.r_[mean - basis['lower'], basis['upper'] - mean]
    def cj(p):
        return np.r_[basis['cmat'], -basis['cmat']]
    return loss, con, cj

def certificate(p, loss, con, cj):
    slack = np.r_[p[1:], con(p)]
    jac = np.r_[np.eye(len(p))[1:], cj(p)]
    active = slack < 1e-6
    grad = loss(p)[1]
    dual = nnls(jac[active].T, grad, maxiter=10000)[0] if active.any() else np.empty(0)
    return dict(stationarity=float(np.max(abs(grad - (jac[active].T @ dual if active.any() else 0.)))), primalViolation=float(max(0., -slack.min())), complementarity=float(max(abs(dual * slack[active]), default=0.)))

def optimize(basis, spec, calibration=None, start=None):
    loss, con, cj = objective(basis, spec, calibration)
    result = minimize(loss, basis['start'] if start is None else start, jac=True, method='SLSQP', bounds=Bounds(np.r_[-np.inf, np.zeros(len(basis['start']) - 1)], np.full(len(basis['start']), np.inf)), constraints=[dict(type='ineq', fun=con, jac=cj)], options=dict(ftol=1e-12, maxiter=1800))
    cert = certificate(result.x, loss, con, cj)
    if not result.success or cert['stationarity'] >= 3e-5 or cert['primalViolation'] >= 1e-7 or cert['complementarity'] >= 1e-6:
        raise RuntimeError(str(dict(message=result.message, **cert)))
    return result.x, dict(objective=float(result.fun), iterations=int(result.nit), message=result.message, **cert)

def calibrate(basis, initial, delta):
    residual = ind.target_residual(basis['z'][basis['train']] @ initial, basis['rows'], True)
    attenuation = 1. / np.hypot(1., residual / delta)
    cm = basis['cm']
    return dict(gamma=float(attenuation[cm].mean() / attenuation[~cm].mean()), communityMeanAttenuation=float(attenuation[cm].mean()), officialMeanAttenuation=float(attenuation[~cm].mean()), initialParameters=initial.tolist(), initialResiduals=residual.tolist(), zeroLimit=1., definition='mean(A)_comm / mean(A)_official; A=abs(rho_tilde_prime(r))/(2*abs(r)); continuous limit A(0)=1')
