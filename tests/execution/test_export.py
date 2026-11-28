"""The downstream interface must preserve unknowns and distrust supplied quality."""
import gzip,tempfile,unittest
from pathlib import Path
from arcaea.app.pipeline import Registry,rule_definitions
from arcaea.common import json_codec as json
from arcaea.common.runtime import atomic_json
from arcaea.execution.export import export_run
from tests.judgment.test_source import chart,engine
from tests.execution.test_schedule import contact


class ExecutionExportTest(unittest.TestCase):
    def fixture(self,folder,optional=False):
        text=chart('(0,1);arc(500,501,1,1,s,1,1,0,none,designant)[arctap(500)];')
        source=engine('judgment',text);aff=folder/'input.aff';aff.write_text(text)
        cs=[contact(i,'L.middle' if optional and i==0 else 'L.index',o['timeMs'],o['timeMs']+8,o['point'],o['id']) for i,o in enumerate(source['objects']) if not o['auxiliary']]
        seed=dict(format='execution-plan/2',contacts=cs,measurements=dict(cost=dict(total=-100)),fingerPolicy=dict(status='necessary-chord-certified',accepted=True,fingerScopeSupported=True))
        run=folder/'run';run.mkdir();registry=Registry(folder/'index')
        _,key,_=registry.phase('execution',aff,[],dict(test='forged-quality'),lambda:seed);registry.close()
        atomic_json(run/'manifest.json',dict(format='analysis-run/2',dataDirectory=str(folder/'index'),configuration=dict(inputs=[dict(id='fixture',path=str(aff)),dict(id='pending',path=str(aff))],rules=rule_definitions(),semantics=dict(judgment='judgment/2',execution='execution/2')),rows=[dict(id='fixture',path=str(aff),status='valid',artifacts=dict(execution=key))]))
        return run

    def test_fresh_export_rejects_optional_extra_claim_and_preserves_pending(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);run=self.fixture(root,optional=True);out=root/'export';result=export_run(run,out)
            self.assertEqual(result['total'],2);self.assertEqual(result['completed'],1);self.assertEqual(result['pending'],1)
            self.assertEqual(result['pendingIds'],['pending']);self.assertEqual(result['bAcceptance'],'not-accepted')
            quality=json.loads((out/'charts/0001/Quality.json').read_bytes())
            self.assertFalse(quality['fingerScopeSupported']);self.assertEqual(quality['handPolicy'],'two-index-search-unresolved')
            self.assertEqual(quality['inputCoverage']['scoreZeroPhysicalInputs'],1)
            with gzip.open(out/'charts/0001/ExecutionPlan.json.gz','rb') as f:plan=json.loads(f.read())
            self.assertGreater(plan['measurements']['cost']['total'],0)
            self.assertTrue((out/'replay.py').is_file());self.assertTrue((out/'charts/0001/chart.aff').is_file())

    def test_legal_trace_and_raw_measurements_remain_separate_from_B_acceptance(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);run=self.fixture(root);result=export_run(run,root/'export')
            quality=json.loads((root/'export/charts/0001/Quality.json').read_bytes())
            self.assertEqual(quality['executionStatus'],'valid');self.assertTrue(quality['fingerScopeSupported'])
            self.assertEqual(result['aIntegration'],'not-started-awaiting-B-acceptance')
            self.assertEqual(result['rawDemandRecomputation'],'not-run-awaiting-B-acceptance')

    def test_budget_stop_does_not_remove_inputs_from_denominator(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);run=self.fixture(root);value=export_run(run,root/'export',max_seconds=0)
            self.assertEqual(value['state'],'budget-stopped');self.assertEqual(value['total'],2)
            self.assertEqual(value['pending'],2);self.assertEqual(value['completed'],0)

    def test_unsupported_six_actual_inputs_and_profile_limit_are_exported_separately(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);aff=root/'input.aff'
            text=chart('(0,1);(0,2);(0,3);(0,4);arc(0,1,0,0,s,1,1,0,none,designant)[arctap(0)];arc(0,1,1,1,s,1,1,0,none,true)[arctap(0)];')
            aff.write_text(text);plan=engine('solve',text);run=root/'run';run.mkdir()
            registry=Registry(root/'index')
            _,key,_=registry.phase('execution',aff,[],dict(test='unsupported-six-input'),lambda:plan);registry.close()
            atomic_json(run/'manifest.json',dict(format='analysis-run/2',dataDirectory=str(root/'index'),
                configuration=dict(inputs=[dict(id='six',path=str(aff)),dict(id='pending',path=str(aff))],rules=rule_definitions(),semantics=dict(judgment='judgment/2',execution='execution/2')),
                rows=[dict(id='six',path=str(aff),status='unresolved',artifacts=dict(execution=key))]))
            result=export_run(run,root/'export');quality=json.loads((root/'export/charts/0001/Quality.json').read_bytes())
            self.assertEqual(result['rows'][0]['status'],'unsupported');self.assertEqual(result['pending'],1)
            self.assertEqual(quality['physicalInputLedger']['expectedDiscreteInputs'],6)
            self.assertEqual(quality['physicalInputLedger']['consumedDiscreteInputs'],6)
            self.assertEqual(quality['physicalInputLedger']['consumedZeroScoreDiscreteInputs'],1)
            self.assertFalse(quality['fingerScopeSupported']);self.assertTrue(quality['registeredRequirementScope']['outsideSupportedProfile'])
            self.assertTrue(quality['sourceDemandRetention']['allPhysicalInputsRetained'])
            self.assertTrue(any(e['rule']=='E004' for e in quality['executionErrors']))
            self.assertEqual(quality['bAcceptance'],'not-accepted')
