"""Artifact reuse/resume and process cleanup across actual CLI boundaries."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch
from arcaea.common.paths import ROOT
from arcaea.common import json_codec as json
from arcaea.app.pipeline import native,configuration


class PipelineTest(unittest.TestCase):
    def test_cli_does_not_report_success_for_a_dye_order_ambiguous_plan(self):
        from arcaea.app.cli import result_output
        from contextlib import redirect_stdout
        from io import StringIO
        from types import SimpleNamespace
        plan=dict(report=dict(status='valid',timelineAudit=dict(ambiguities=[dict(kind='simultaneous-color-priority')])),
                  fingerPolicy=dict(status='two-index-witness'))
        with redirect_stdout(StringIO()):
            self.assertEqual(result_output(plan,SimpleNamespace(output=None)),1)

    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(dir=ROOT/'runtime',prefix='pipeline-test-');self.addCleanup(self.temp.cleanup)
        self.folder=Path(self.temp.name);self.aff=self.folder/'sample.aff'
        self.aff.write_text('AudioOffset:0\n-\ntiming(0,150,4);(0,1);(100,4);hold(300,1000,2);')

    def cli(self,*args,code=0):
        result=subprocess.run([str(ROOT/'analyzer'),*map(str,args)],cwd=self.folder,text=True,capture_output=True)
        self.assertEqual(result.returncode,code,result.stderr);return result

    def test_help_is_english_and_rules_have_unique_ids(self):
        self.assertIn('joint execution',self.cli('--help').stdout)
        decks=json.loads(self.cli('rules','--json').stdout);ids=[r['id'] for d in decks for r in d['rules']]
        self.assertEqual(len(ids),len(set(ids)));self.assertTrue(all(r['witnesses'] for d in decks for r in d['rules']))

    def test_cache_and_resume_restore_subset_and_data_directory(self):
        data=self.folder/'data';first=self.folder/'first';second=self.folder/'second'
        self.cli('run','--file',self.aff,'--data',data,'--output',first)
        a=json.loads((first/'manifest.json').read_bytes());self.assertEqual(a['total'],1);self.assertEqual(a['counts']['valid'],1)
        self.assertFalse(a['configuration']['annotationInput']);self.assertFalse(a['configuration']['officialInput'])
        self.assertFalse(any(a['rows'][0]['cacheHits'].values()))
        self.cli('run','--file',self.aff,'--data',data,'--output',second)
        b=json.loads((second/'manifest.json').read_bytes());self.assertTrue(all(b['rows'][0]['cacheHits'].values()))
        self.cli('run','--resume',first)
        resumed=json.loads((first/'manifest.json').read_bytes());self.assertEqual(resumed['rows'],a['rows']);self.assertEqual(resumed['total'],1)
        self.cli('run','--resume',first,'--beam-width','13',code=2)
        self.assertEqual(json.loads((first/'manifest.json').read_bytes())['rows'],a['rows'])

    def test_unsupported_chart_stays_in_denominator(self):
        self.aff.write_text('AudioOffset:0\nTimingPointDensityFactor:-1\n-\ntiming(0,150,4);hold(0,1000,1);')
        out=self.folder/'special'
        self.cli('run','--file',self.aff,'--data',self.folder/'data','--output',out,code=1)
        m=json.loads((out/'manifest.json').read_bytes());self.assertEqual(m['completed'],1);self.assertEqual(m['total'],1)
        self.assertEqual(m['counts']['unsupported'],1);self.assertNotIn('execution',m['rows'][0]['artifacts'])

    def test_implementation_revision_invalidates_phases_without_overwriting_old_evidence(self):
        data=self.folder/'data';first=self.folder/'before';second=self.folder/'after'
        self.cli('run','--file',self.aff,'--data',data,'--output',first)
        before=json.loads((first/'manifest.json').read_bytes())
        rules=self.folder/'rules';shutil.copytree(ROOT/configuration()['rules'],rules)
        deck=rules/'execution.json';spec=json.loads(deck.read_bytes())
        spec['implementationRevision']='cache-invalidation-fixture/1';deck.write_text(json.dumps(spec))
        profile=configuration();profile['rules']=str(rules);profile_path=self.folder/'profile.json'
        profile_path.write_text(json.dumps(profile))
        self.cli('--config',profile_path,'run','--file',self.aff,'--data',data,'--output',second)
        after=json.loads((second/'manifest.json').read_bytes())
        self.assertFalse(any(after['rows'][0]['cacheHits'].values()))
        self.assertTrue(all(before['rows'][0]['artifacts'][s]!=after['rows'][0]['artifacts'][s] for s in ('judgment','execution','demands')))
        self.assertEqual(json.loads((first/'manifest.json').read_bytes()),before)

    def test_execution_audit_keeps_pending_rows_and_does_not_accept_b(self):
        out=self.folder/'run';report=self.folder/'audit.json';details=self.folder/'details'
        self.cli('run','--file',self.aff,'--data',self.folder/'data','--output',out,'--stages','judgment','execution')
        self.cli('execution','audit','--run',out,'--output',report,'--details',details)
        result=json.loads(report.read_bytes())
        self.assertEqual(result['total'],1)
        self.assertFalse(result['bAcceptance']['accepted'])
        self.assertFalse(any(result['dataPolicy'].values()))
        self.assertTrue(Path(result['rows'][0]['details']).is_file())
        m=json.loads((out/'manifest.json').read_bytes());m['configuration']['inputs'].append(dict(id='pending',path=str(self.aff),song_id='pending'))
        (out/'manifest.json').write_text(json.dumps(m))
        self.cli('execution','audit','--run',out,'--output',report,code=1)
        result=json.loads(report.read_bytes())
        self.assertEqual(result['total'],2)
        self.assertEqual(result['counts']['status']['pending'],1)
        self.assertEqual(result['completed'],1)

    def test_reference_check_keeps_unmapped_actions_in_denominator(self):
        out=self.folder/'reference-run';report=self.folder/'reference-result.json';reference=self.folder/'references.json'
        self.cli('run','--file',self.aff,'--data',self.folder/'data','--output',out,'--stages','judgment','execution')
        m=json.loads((out/'manifest.json').read_bytes());chart_id=m['rows'][0]['id']
        reference.write_text(json.dumps(dict(format='execution-video-reference/1',channelToLogicalHand=dict(mapping={'cyan':'L'},status='test-fixture'),clips=[dict(id='fixture',chartId=chart_id,split='development',videoSeconds=[0,1],actions=[dict(sourceKey=dict(kind='tap',rawTimeMs=0,point=[-.25,0]),channel='cyan',finger=None),dict(sourceKey=dict(kind='tap',rawTimeMs=99999,point=[-.25,0]),channel='cyan',finger=None)])])))
        self.cli('execution','reference','--run',out,'--references',reference,'--output',report,code=1)
        result=json.loads(report.read_bytes())
        self.assertEqual(result['actions'],2)
        self.assertEqual(result['counts']['unmapped-source'],1)
        self.assertEqual(result['matchedClips'],0)
        self.assertFalse(result['usedBySearch'])
        self.assertFalse(result['bAccepted'])
        self.assertTrue(result['rawMetricsPreserved'])
        self.assertFalse(result['qualificationUsesCandidateHands'])
        self.assertEqual(result['policyQualifiedClearReferenceActions'],2)

    def test_two_workers_share_identical_content_and_preserve_resume(self):
        duplicate=self.folder/'copy.aff';duplicate.write_text(self.aff.read_text())
        out=self.folder/'parallel';data=self.folder/'parallel-data'
        self.cli('run','--file',self.aff,'--file',duplicate,'--workers','2','--data',data,'--output',out)
        a=json.loads((out/'manifest.json').read_bytes())
        self.assertEqual(a['completed'],2);self.assertEqual(a['counts']['valid'],2)
        self.assertEqual([r['id'] for r in a['rows']],['sample','copy'])
        self.assertEqual(a['rows'][0]['artifacts'],a['rows'][1]['artifacts'])
        self.cli('run','--resume',out,'--workers','2')
        self.assertEqual(json.loads((out/'manifest.json').read_bytes())['rows'],a['rows'])

    def test_worker_timeout_stops_owned_children(self):
        script=self.folder/'slow';script.write_text('#!/bin/sh\nsleep 30 &\nwait\n');script.chmod(0o755)
        config=configuration();config['engine']=str(script)
        with patch('arcaea.app.pipeline.configuration',return_value=config):
            with self.assertRaisesRegex(ValueError,'process group was stopped'):
                native('judgment',self.aff,timeout=.1,work=self.folder/'worker')
        process=json.loads((self.folder/'worker/process.json').read_bytes())
        # No live (non-zombie) process may retain the owned group after cleanup.
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():continue
            try:
                stat=(entry/'stat').read_text().split(') ',1)[1].split()
                self.assertFalse(int(stat[2])==process['pgid'] and stat[0]!='Z')
            except (FileNotFoundError,ProcessLookupError):pass

    def test_old_bundle_is_rejected_for_new_execution_facts(self):
        facts=native('demands',self.aff)
        path=self.folder/'facts.json';path.write_text(json.dumps(facts))
        selected=json.loads((ROOT/'models/active.json').read_bytes())['modelVersion']
        result=subprocess.run([str(ROOT/'build/current/analyzer-server'),'score-record','--input',str(path),'--model',str(ROOT/'models'/selected/'model.json'),'--root',str(ROOT)],text=True,capture_output=True)
        self.assertNotEqual(result.returncode,0);self.assertIn('recalibration',result.stderr)


class ReferencePolicyScopeTest(unittest.TestCase):
    def scope(self,notes,channels):
        from tests.judgment.test_source import engine,chart
        from arcaea.execution.reference import reference_policy_scope
        source=engine('judgment',chart(notes));discrete=[o for o in source['objects'] if o['kind'] in ('tap','sky')]
        clip=dict(actions=[dict(sourceKey=dict(kind=o['kind'],rawTimeMs=o['timeMs']+source['timeOriginMs'],point=o['point']),channel=channels[i]) for i,o in enumerate(discrete)])
        return source,clip,reference_policy_scope(source,clip,{'cyan':'L','magenta':'R'},2,['L.index','R.index'])

    def test_same_hand_pair_scope_has_an_independent_physical_witness(self):
        from tests.judgment.test_source import engine,chart
        from tests.execution.test_schedule import contact
        notes='(0,1);arc(0,1,-.5,-.5,s,1.61,1.61,0,none,true)[arctap(0)];'
        source,clip,scope=self.scope(notes,['cyan','cyan'])
        self.assertTrue(all(a['status']=='out-of-policy-reference' for a in scope['actions']))
        proof=scope['packets'][0];self.assertEqual(proof['minimumKnownExtraFingers'],1)
        self.assertEqual(proof['maximumNecessaryExtrasWithoutControls'],0)
        objects=[o for o in source['objects'] if o['kind'] in ('tap','sky')]
        def check(names):
            cs=[contact(i,names[i],o['timeMs'],o['timeMs']+8,o['point'],o['id']) for i,o in enumerate(objects)]
            return engine('check',chart(notes),plan=dict(format='execution-plan/2',contacts=cs))
        two=check(['L.index','R.index']);self.assertEqual(two['report']['status'],'valid')
        self.assertEqual(two['fingerPolicy']['status'],'two-index-witness')
        one=check(['L.index','L.index']);self.assertEqual(one['report']['status'],'unresolved')
        extra=check(['L.index','L.middle']);self.assertEqual(extra['report']['status'],'valid')
        self.assertFalse(extra['fingerPolicy']['fingerScopeSupported'])

    def test_necessary_three_and_four_downs_keep_same_hand_pairs_in_scope(self):
        for notes,channels in [('(0,1);(0,2);(0,4);',['cyan','cyan','magenta']),
                               ('(0,1);(0,2);(0,3);(0,4);',['cyan','cyan','magenta','magenta'])]:
            _,_,scope=self.scope(notes,channels)
            self.assertTrue(all(a['status']=='policy-compatible' for a in scope['actions']))

    def test_unknown_incomplete_duplicate_and_continuous_context_stay_scored(self):
        from arcaea.execution.reference import reference_policy_scope
        source,clip,scope=self.scope('(0,1);(0,4);',['cyan',None])
        self.assertFalse(any(a['status']=='out-of-policy-reference' for a in scope['actions']))
        for selected in ([clip['actions'][0]],[clip['actions'][0],clip['actions'][0]]):
            incomplete=reference_policy_scope(source,dict(actions=selected),{'cyan':'L'},2,['L.index','R.index'])
            self.assertTrue(all(a['status']=='unresolved-reference-policy' for a in incomplete['actions']))
        for notes in ('arc(0,2000,0,0,s,1,1,0,none,false);(1000,1);(1000,4);',
                      'hold(0,1000,1);timing(1000,0,4);(1050,2);(1050,4);'):
            _,_,context=self.scope(notes,['cyan','cyan'])
            self.assertTrue(all(a['status']=='unresolved-reference-policy' for a in context['actions']))

    def test_noinput_auxiliary_does_not_create_a_necessary_extra_finger(self):
        _,_,scope=self.scope('timinggroup(noinput){arc(0,2000,0,0,s,1,1,0,none,false);};(1000,1);(1000,4);',['cyan','cyan'])
        self.assertTrue(all(a['status']=='out-of-policy-reference' for a in scope['actions']))
