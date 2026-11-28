"""Exact-window contradictions must not be hidden by label preprocessing."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
from pathlib import Path
import sys
import unittest
ROOT=PROJECT_ROOT
sys.path.insert(0,str(ROOT/'src'))
from arcaea.model.label_audit import ranking_conflicts


def pair(id,left,right,answer):
    ref=lambda sha:dict(sha=sha,startMs=0,endMs=1000)
    task=dict(id=id,axis='aim',left=ref(left),right=ref(right))
    row=dict(payload=dict(taskId=id,answer=answer))
    return task,row


class LabelAuditTest(unittest.TestCase):
    def audit(self,items):return ranking_conflicts({t['id']:t for t,a in items},[a for t,a in items])
    def test_transitive_order_without_a_comparison_cycle_is_valid(self):
        self.assertEqual(self.audit([pair('ab','a','b','left'),pair('bc','b','c','left')]),[])
    def test_strict_cycles_and_tie_conflicts_are_reported(self):
        self.assertTrue(self.audit([pair('ab','a','b','left'),pair('bc','b','c','left'),pair('ca','c','a','left')]))
        self.assertTrue(self.audit([pair('ab','a','b','tie'),pair('ba','b','a','left')]))
    def test_unsure_does_not_create_a_false_ranking_constraint(self):
        self.assertEqual(self.audit([pair('ab','a','b','unsure'),pair('ba','b','a','left')]),[])

if __name__=='__main__':unittest.main()
