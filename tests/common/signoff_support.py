"""Synthetic protocol documents for runner unit tests; native flow has real fixtures."""
import copy


def protocol_report(passed=True):
    row=dict(complete=True,passed=passed,native=dict(status='valid' if passed else 'unresolved',coverage=1 if passed else 0,
        issues=[] if passed else [dict(rule='E001')],sourceIssues=[],timelineAudit=dict(ambiguities=[])),
        scope=dict(accepted=passed,fingerScopeSupported=True),responsibility=dict(violations=[],freshNativeEvidence=True),
        touchArea=dict(minimumStability=1 if passed else 0,threshold=.995,failed=[] if passed else [{}],fixedResponsibility=True),
        motion=dict(yellowLineClear=passed,invalidRouteConditions=0,route=dict(untimedDisplacements=0)),
        physicalInputs=dict(requiredDiscrete=0,consumedDiscrete=0,missingDiscreteSources=[],requiredHoldActivations=0,missingHoldActivations=[]),
        perturbationsApplied=False,robustnessRequired=False)
    rows=[]
    for view in ('original','mirror'):
        rows.append(dict(copy.deepcopy(row),view=view,nominal=True,domain=None,direction=None))
    return dict(format='eda-signoff/2',protocol='dual-nominal-native/1',passed=passed,softwareAccepted=passed,complete=True,
        producerReportsTrusted=False,relativeBaselineWaiver=False,robustnessRequired=False,
        expectedScenarios=2,actualScenarios=2,scenarios=rows,views={r['view']:dict(passed=passed,scenario=i) for i,r in enumerate(rows)},
        robustnessDiagnostics=dict(requested=False,requiredForAcceptance=False))
