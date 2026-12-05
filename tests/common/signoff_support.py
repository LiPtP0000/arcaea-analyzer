"""Synthetic protocol documents for runner unit tests; native flow has real fixtures."""
import copy


def protocol_report(passed=True):
    row=dict(complete=True,passed=passed,native=dict(status='valid' if passed else 'unresolved',coverage=1 if passed else 0,
        issues=[] if passed else [dict(rule='E001')],sourceIssues=[],timelineAudit=dict(ambiguities=[])),
        scope=dict(accepted=passed,fingerScopeSupported=True),responsibility=dict(violations=[]),
        touchArea=dict(minimumStability=1 if passed else 0,threshold=.995,failed=[] if passed else [{}],fixedResponsibility=True),
        motion=dict(yellowLineClear=passed,invalidRouteConditions=0))
    rows=[]
    for view in ('original','mirror'):
        rows.append(dict(copy.deepcopy(row),view=view,nominal=True,domain=None,direction=None))
        for direction in range(6):rows.append(dict(copy.deepcopy(row),view=view,nominal=False,domain=0,direction=direction))
    return dict(format='eda-signoff/1',protocol='absolute-native-multicorner/1',passed=passed,complete=True,
        producerReportsTrusted=False,relativeBaselineWaiver=False,domainCount=1,
        domains=[dict(id=0,windows=[dict(contact='unit-fixture',finger='L.index',startMs=0,endMs=1)])],
        expectedScenarios=14,actualScenarios=14,scenarios=rows)
