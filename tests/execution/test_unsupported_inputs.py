"""Unsupported family requirements survive as actual unaccepted input traces."""
import unittest
from tests.execution import test_retime as retime_fixtures
from tests.judgment.test_source import chart,engine


class UnsupportedInputTest(unittest.TestCase):
    settings=retime_fixtures.RetimeTest.settings

    def notes(self,time=0,mirror=False,zero=False):
        flip=lambda x:1-x if mirror else x
        result=[f'({time},{5-i if mirror else i});' for i in range(1,5)]
        for x in (0,1):
            kind='designant' if zero and x==0 else 'true'
            result.append(f'arc({time},{time+1},{flip(x)},{flip(x)},s,1,1,0,none,{kind})[arctap({time})];')
        return result

    def test_selected_six_inputs_are_complete_but_never_accepted_or_supported(self):
        for shift,mirror,reverse,zero in [(0,False,False,False),(2000,True,False,False),(1000,False,True,False),(0,False,False,True)]:
            notes=self.notes(shift,mirror,zero)
            if zero:notes.append(f'timinggroup(noinput){{arc({shift},{shift+1000},0,1,s,1,1,1,none,false);}};')
            text=chart(''.join(reversed(notes) if reverse else notes));source=engine('judgment',text);plan=engine('solve',text)
            required={o['id'] for o in source['objects'] if o['kind'] in ('tap','sky') and not o['auxiliary']}
            ledger=plan['report']['timelineAudit']['physicalInputConsumptions']
            self.assertEqual(len(required),6);self.assertEqual({p['source'] for p in ledger},required)
            self.assertEqual(len(plan['report']['judgmentHits']),6)
            self.assertEqual(plan['report']['physicalContactPeak'],6)
            self.assertTrue(any(i['rule']=='E004' for i in plan['report']['issues']))
            self.assertFalse(plan['fingerPolicy']['accepted']);self.assertFalse(plan['fingerPolicy']['fingerScopeSupported'])
            self.assertEqual(plan['inputProfile']['maximumSimultaneousContacts'],5)
            self.assertEqual(plan['selection'],'unsupported-source-demand-preserved')
            retention=plan['sourceDemandRetention']
            self.assertTrue(retention['allPhysicalInputsRetained']);self.assertFalse(retention['scopeExpanded'])
            self.assertFalse(retention['accepted']);self.assertEqual(retention['missingPhysicalSources'],[])
            self.assertTrue(retention['profileCapacityIssueRetained'])
            scope=plan['fingerPolicy']['registeredRequirementScope']
            self.assertTrue(scope['outsideSupportedProfile']);self.assertEqual(scope['maximumRegisteredLocalLowerBound'],6)
            self.assertFalse(scope['globalTwoIndexImpossibilityClaim'])
            self.assertIn('twoIndexCandidate',plan);self.assertIn('diagnosticAlternative',plan)
            self.assertEqual(len(plan['twoIndexCandidate']['report']['timelineAudit']['physicalInputConsumptions']),2)
            self.assertEqual(len(plan['diagnosticAlternative']['report']['timelineAudit']['physicalInputConsumptions']),5)
            self.assertEqual(len([c for c in plan['contacts'] if 'thumb' in c['finger']]),2)
            self.assertFalse(any('ring' in c['finger'] for c in plan['contacts']))
            self.assertEqual(sum(p['zeroScoreInput'] for p in ledger),int(zero))
            checked=engine('check',text,plan=plan)
            for key in ('report','measurements','fingerPolicy','executionQualityMeasurements'):self.assertEqual(plan[key],checked[key])

    def test_known_two_index_and_supported_necessary_families_stay_separate(self):
        ordinary=engine('solve',chart('(0,1);(0,4);'))
        self.assertTrue(ordinary['fingerPolicy']['accepted']);self.assertNotIn('sourceDemandRetention',ordinary)
        self.assertIsNone(ordinary['fingerPolicy']['registeredRequirementScope']['maximumRegisteredLocalLowerBound'])
        for count in (3,4,5):
            notes=[f'(0,{i});' for i in range(1,min(count,4)+1)]
            if count==5:notes.append('arc(0,1,.5,.5,s,1,1,0,none,true)[arctap(0)];')
            p=engine('solve',chart(''.join(notes)))
            self.assertTrue(p['fingerPolicy']['accepted']);self.assertTrue(p['fingerPolicy']['fingerScopeSupported'])
            self.assertEqual(len(p['report']['timelineAudit']['physicalInputConsumptions']),count)
            self.assertFalse(p['fingerPolicy']['registeredRequirementScope']['outsideSupportedProfile'])
            self.assertNotIn('sourceDemandRetention',p)

    def test_a_complete_core_does_not_claim_whole_source_completion_after_budget(self):
        text=chart(''.join(self.notes(0)+self.notes(1000)))
        # Restrict only this contract's bounded extension, independently of
        # whether an optional convenience optimization is enabled.
        import os,tempfile
        from pathlib import Path
        from unittest.mock import patch
        from arcaea.app.pipeline import configuration,rule_definitions
        from arcaea.common import json_codec as json
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp);rules=rule_definitions();rules['execution.json']['search']['unsupportedPacketRetention']['maximumPackets']=1
            for name,value in rules.items():(folder/name).write_text(json.dumps(value))
            config=configuration();config['rules']=str(folder);path=folder/'profile.json';path.write_text(json.dumps(config))
            with patch.dict(os.environ,ANALYZER_CONFIG=str(path)):p=engine('solve',text)
        candidate=p['unsupportedDemandCandidate'];r=candidate['sourceDemandRetention']
        self.assertFalse(r['allPhysicalInputsRetained']);self.assertTrue(r['budgetExhausted'])
        self.assertEqual(r['requiredDiscreteInputs'],12);self.assertEqual(r['actualDiscreteInputs'],11)
        self.assertEqual(len(r['requiredDiscreteSources']),12);self.assertEqual(len(r['missingPhysicalSources']),1)
        self.assertNotEqual(p['selection'],'unsupported-source-demand-preserved')
        self.assertFalse(p['fingerPolicy']['accepted'])
