"""Eight load explanation adapter; no production or S-index changes."""
LOADS=('burst','endurance','aim','arc','rhythm','coordination','multi','reading')
ROLE={k:k for k in LOADS}
ROLE.update(trajectory='arc',multi_required='multi',multi_geometry='multi')
BASE=('density','occupation')

def explain(point, reference_point=None, role_map=None):
    roles=dict(ROLE)
    for key,role in (role_map or {}).items():
        if key in BASE or role not in LOADS or (key in ROLE and ROLE[key]!=role):raise ValueError("Invalid additional feature role: "+key)
        roles[key]=role
    contributions={k:0. for k in LOADS}; sensitivities={k:0. for k in LOADS}
    base=0.
    for key,value in point['axisContributions'].items():
        if key in BASE:base+=value
        elif key in roles:contributions[roles[key]]+=value
        else:raise ValueError('Unknown explanation role: '+key)
    for key,value in point['localSensitivity'].items():
        if key in roles:sensitivities[roles[key]]+=value
    total=sum(sensitivities.values())
    accounted=point['intercept']+base+sum(contributions.values())
    if abs(accounted-point['estimate'])>=1e-9:raise ValueError('Eight-load ledger fails reconciliation')
    return dict(estimate=point['estimate'],intercept=point['intercept'],baseBlock=dict(title='基础物量',contribution=base,features=[k for k in BASE if k in point['axisContributions']]),
                loads={k:dict(contribution=contributions[k],localSensitivity=sensitivities[k],marginalShare=sensitivities[k]/total if total>0 else None) for k in LOADS},
                marginalShareDefined=total>0,reconciliationError=abs(accounted-point['estimate']),
                affIndependentDemandIndex=(reference_point or point)['affIndependentDemandIndex'],
                sensitivityConvention='Sum of partial slopes under a common unit perturbation of constituent normalized coordinates; base excluded; no chain rule through imputation',
                imputedPopulationAxes=point.get('imputedPopulationAxes',[]))
