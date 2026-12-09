"""Joint AFF identification and automatic cover generation; no teacher plan."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tests.execution.test_schedule import contact
from tests.judgment.test_source import chart, engine
from arcaea.app.pipeline import configuration
from arcaea.execution.ruler_validation import mirrored_aff, source_mapping


def ending(extra=''):
    return chart('hold(0,3449,2);hold(0,3449,3);'
                 'arc(0,3449,.5,.38,s,0,0,0,none,false);'
                 'arc(0,3449,.5,.63,s,0,0,1,none,false);'+extra)


class AffIdentificationTest(unittest.TestCase):
    def test_coverage_and_four_down_evidence_are_identified_together(self):
        text=ending('(1000,1);(1000,2);(1000,3);(1000,4);')
        report=engine('identify',text)
        self.assertEqual(report['format'],'aff-constraint-identification/1')
        self.assertFalse(report['executionPlanRead'])
        self.assertFalse(report['labelsRead'])
        self.assertFalse(report['e007ExemptionsCreated'])
        covers=[c for c in report['sharedCoverCandidates'] if c['automaticSingleContactCandidate']]
        self.assertGreaterEqual(len(covers),2)
        self.assertTrue(all(c['fixedPointWitness'] and c['executionAdmissionPending'] for c in covers))
        necessary=report['necessaryMultiFingerEvidence']
        self.assertTrue(any(c['minimumDistinctFingers']>=4 and len(c['downSources'])>=4 for c in necessary))
        self.assertTrue(report['coupledCandidates'])
        self.assertTrue(all(not c['independentChunkCompositionAllowed'] for c in report['coupledCandidates']))
        self.assertIsNone(report['globalMinimumContacts'])

    def test_hold_onset_consumes_a_down_only_when_its_box_is_separate(self):
        for lane, count in ((2, 4), (3, 3)):
            text=chart(f'hold(0,350,{lane});(0,3);'
                       'arc(0,1,.5,.5,s,1,1,3,none,true)[arctap(0)];'
                       'arc(0,1,1,1,s,1,1,3,none,true)[arctap(0)];')
            for aff in (text, mirrored_aff(text)):
                with self.subTest(lane=lane, mirrored=aff!=text):
                    source=engine('judgment',aff)
                    hold=next(o['id'] for o in source['objects'] if o['kind']=='hold')
                    proofs=[p for p in engine('identify',aff)['necessaryMultiFingerEvidence']
                            if p['kind']=='distinct-down-no-roll']
                    self.assertEqual(len(proofs),1)
                    self.assertEqual(proofs[0]['minimumDistinctFingers'],count)
                    self.assertEqual(hold in proofs[0]['downSources'],count==4)

    def test_one_certified_contact_can_activate_both_overlapping_holds(self):
        text=chart('hold(0,350,2);hold(0,450,2);(0,3);'
                   'arc(0,1,.25,.25,s,1,1,3,none,true)[arctap(0)];'
                   'arc(0,1,.75,.75,s,1,1,3,none,true)[arctap(0)];')
        objects=engine('judgment',text)['objects']
        contacts=[contact(0,'L.thumb',0,451,[.25,0])]
        for o in objects:
            if o['kind']=='tap':
                contacts.append(contact(len(contacts),'R.thumb',0,8,o['point'],o['id']))
            if o['kind']=='sky':
                finger='L.index' if o['point'][0]<.5 else 'R.index'
                contacts.append(contact(len(contacts),finger,0,8,o['point'],o['id']))
        plan=dict(format='execution-plan/2',contacts=contacts)
        checked=engine('check',text,plan=plan)
        activations=checked['report']['timelineAudit']['holdActivations']
        self.assertEqual([a['contact'] for a in activations],['c0','c0'])
        self.assertEqual(checked['report']['physicalContactPeak'],4)
        self.assertTrue(checked['fingerPolicy']['fingerScopeSupported'])
        self.assertTrue(engine('signoff',text,plan=plan)['signoff']['passed'])

    def test_short_packet_requires_actual_color_owners_when_remote_anchor_is_missing(self):
        text=chart('arc(0,2000,0,0,s,1,1,0,none,false);'
                   'arc(0,2000,1,1,s,1,1,1,none,false);(600,2);(600,3);', bpm=240)
        taps=[o for o in engine('judgment',text)['objects'] if o['kind']=='tap']
        for end in (900,550):
            with self.subTest(end=end):
                contacts=[contact(0,'L.index',0,end,[0,5.5/8.5]),
                          contact(1,'R.index',0,2000,[1,5.5/8.5])]
                for i,tap in enumerate(taps):
                    finger='L.middle' if tap['point'][0]<.5 else 'R.middle'
                    contacts.append(contact(i+2,finger,600,608,tap['point'],tap['id']))
                if end==550:
                    contacts.append(contact(4,'L.index',590,620,[-.25,0]))
                plan=dict(format='execution-plan/2',contacts=contacts)
                checked=engine('check',text,plan=plan)
                self.assertTrue(checked['report']['issues'])
                self.assertEqual(checked['fingerPolicy']['fingerScopeSupported'],end==900)
                scenarios=engine('signoff',text,plan=plan)['signoff']['scenarios']
                self.assertEqual([v['scope']['fingerScopeSupported'] for v in scenarios],[end==900]*2)

    def test_solver_discovers_two_index_cover_without_explicit_points_or_roles(self):
        result=engine('solve',ending(),settings=dict(beamWidth=12))
        self.assertEqual(result['report']['coverage'],1)
        self.assertEqual(result['report']['status'],'valid')
        self.assertFalse(result['report']['timelineAudit']['ambiguities'])
        self.assertEqual(result['fingerPolicy']['status'],'two-index-witness')
        self.assertFalse(result.get('techniqueInvocations'))
        self.assertEqual(result['search']['searchUnit'],'PhraseMacro')
        self.assertEqual({c['finger'] for c in result['contacts']},{'L.index','R.index'})
        self.assertTrue(result['executionQualityMeasurements']['motionReview']['yellowLineClear'])
        for c in result['contacts']:
            if len(c['sources'])>=2:
                self.assertTrue(all(k['point']==c['path'][0]['point'] for k in c['path']))
        # Replay contacts and proposed source assignments; discard all success claims.
        checked=engine('check',ending(),plan=dict(format=result['format'],contacts=result['contacts']))
        self.assertEqual(checked['report']['status'],'valid')
        self.assertTrue(checked['fingerPolicy']['accepted'])

    def test_shared_cover_arrivals_remain_coupled_after_prior_hand_work(self):
        text=chart('hold(966,1139,2);hold(1139,1312,3);'
                   'arc(1311,1312,.5,.5,s,1,1,3,none,true)[arctap(1311)];'
                   'hold(2000,5449,2);hold(2000,5449,3);'
                   'arc(2000,5449,.5,.38,s,0,0,0,none,false);'
                   'arc(2000,5449,.5,.63,s,0,0,1,none,false);')
        source=engine('judgment',text)
        tail={o['id'] for o in source['objects'] if o['timeMs']+source['timeOriginMs']==2000}
        result=engine('solve',text,settings=dict(beamWidth=12,nativeDraftOnly=True))
        issues=[e for e in result['report']['issues'] if any(x in tail for x in e['sources'])]
        self.assertFalse(issues)
        checked=engine('check',text,plan=dict(format=result['format'],contacts=result['contacts']))
        required={t['id'] for t in source['judgments'] if t['source'] in tail}
        actual={h['judgment'] for h in checked['report']['judgmentHits']}
        self.assertLessEqual(required,actual)
        self.assertFalse([e for e in checked['report']['issues'] if any(x in tail for x in e['sources'])])

    def test_per_time_intersection_does_not_claim_one_fixed_cover(self):
        # A Hold overlaps the Arc at every time, but the leftmost and rightmost
        # Arc acceptance intervals have no fixed common point.
        report=engine('identify',chart('hold(0,1000,2);arc(0,1000,-.2,.7,s,0,0,0,none,false);'))
        self.assertFalse(report['sharedCoverCandidates'])
        self.assertFalse(report['missingCoverMeansImpossible'])
        self.assertFalse(report['allTimingAlternativesEnumerated'])
        self.assertFalse(report['necessaryMultiFingerEvidence'])

    def test_mixed_color_geometry_does_not_enable_e007_or_single_contact(self):
        report=engine('identify',chart('arc(0,1000,.4,.45,s,0,0,0,none,false);'
                                       'arc(0,1000,.4,.45,s,0,0,1,none,false);'))
        self.assertTrue(report['sharedCoverCandidates'])
        for c in report['sharedCoverCandidates']:
            self.assertTrue(c['mixedColors'])
            self.assertFalse(c['automaticSingleContactCandidate'])
            self.assertFalse(c['e007Exempt'])

    def test_reflection_preserves_cover_geometry_and_packet_lower_bounds(self):
        text=ending('(1000,1);(1000,2);(1000,3);(1000,4);')
        mirrored=mirrored_aff(text)
        a,b=engine('identify',text),engine('identify',mirrored)
        mapping=source_mapping(engine('judgment',text),engine('judgment',mirrored))
        peers={frozenset(c['sources']):c for c in b['sharedCoverCandidates']}
        self.assertEqual(len(a['sharedCoverCandidates']),len(peers))
        for c in a['sharedCoverCandidates']:
            other=peers[frozenset(mapping[x] for x in c['sources'])]
            self.assertAlmostEqual(c['region']['x'][0],1-other['region']['x'][1],places=9)
            self.assertAlmostEqual(c['region']['x'][1],1-other['region']['x'][0],places=9)
            self.assertEqual(c['automaticSingleContactCandidate'],other['automaticSingleContactCandidate'])
        self.assertEqual(sorted(c['minimumDistinctFingers'] for c in a['necessaryMultiFingerEvidence']),
                         sorted(c['minimumDistinctFingers'] for c in b['necessaryMultiFingerEvidence']))

    def test_nonlinear_curves_use_complete_extrema(self):
        for curve in ('s','b','si','so','sisi','siso','sosi','soso'):
            with self.subTest(curve=curve):
                text=chart(f'hold(0,1000,2);arc(0,1000,.5,.38,{curve},0,0,0,none,false);')
                result=engine('identify',text)
                c=next(c for c in result['sharedCoverCandidates'] if c['automaticSingleContactCandidate'])
                source=engine('judgment',text)
                # A fixed returned point actually covers the complete Source,
                # including the activating down, under independent native replay.
                p=c['points'][0]
                contact=dict(id='cover',finger='L.index',startMs=0,endMs=1000,pressSource=None,
                             sources=[o['id'] for o in source['objects']],
                             path=[dict(timeMs=0,point=p),dict(timeMs=1000,point=p)])
                checked=engine('check',text,plan=dict(format='execution-plan/2',contacts=[contact]))
                self.assertEqual(checked['report']['status'],'valid')

    def test_bounded_identification_stays_explicitly_incomplete(self):
        import shutil
        with tempfile.TemporaryDirectory() as folder:
            root=Path(__file__).resolve().parents[2]
            folder=Path(folder);rules=folder/'rules';shutil.copytree(root/'rules',rules)
            rule=json.loads((rules/'execution.json').read_text())
            rule['search']['affIdentification']['maximumPairChecks']=1
            (rules/'execution.json').write_text(json.dumps(rule))
            config=configuration();config.update(rules=str(rules),engine=str(root/config['engine']))
            target=folder/'config.json';target.write_text(json.dumps(config))
            with patch.dict('os.environ',ANALYZER_CONFIG=str(target)):
                result=engine('identify',ending())
            self.assertEqual(result['status'],'bounded-incomplete')
            self.assertTrue(result['work']['budgetExhausted'])
            self.assertFalse(result['missingCoverMeansImpossible'])

    def test_unrelated_chart_does_not_define_the_point_or_scales(self):
        a=engine('identify',ending())
        b=engine('identify',ending()+'(10000,1);(11000,4);')
        self.assertEqual(a['sharedCoverCandidates'],b['sharedCoverCandidates'])

    def test_zero_score_downs_and_hold_activation_obligations_are_retained(self):
        report=engine('identify',ending()+'arc(5000,6000,0,1,s,1,1,0,none,designant)[arctap(5500)];')
        zero=[d for d in report['freshDownObligations'] if d['scoreWeight']==0]
        self.assertTrue(zero)
        self.assertTrue(all(d['freshPhysicalDownRequired'] and d['zeroScoreStillRequired'] for d in zero))
        self.assertEqual(len(report['holdActivationObligations']),2)
        self.assertTrue(all(h['realDownInsidePresentBoxRequired'] for h in report['holdActivationObligations']))

