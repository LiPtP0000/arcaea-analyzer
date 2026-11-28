"""Independent local-multi acceptance and scope construct checks."""
import copy
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from arcaea.demands.independent import DEFAULTS
from arcaea.demands.multi_evidence import measure,PRIMARY


def fixture():
    objects=[];judgments=[];contacts=[];hits=[]
    for i,(finger,x) in enumerate([('L.index',0.),('R.index',.5),('L.middle',1.)]):
        sid='s'+str(i);cid='c'+str(i);jid='j'+str(i);objects.append(dict(id=sid,kind='tap',group=0,timeMs=1000.,endMs=1000.,point=[x,0.]));judgments.append(dict(id=jid,source=sid,timeMs=1000.))
        contacts.append(dict(id=cid,finger=finger,pressSource=sid,startMs=1000.,endMs=1020.,path=[dict(timeMs=1000.,point=[x,0.]),dict(timeMs=1020.,point=[x,0.])]))
        hits.append(dict(contact=cid,source=sid,judgment=jid,timeMs=1000.))
    cert=dict(id='proof',kind='distinct-down-no-roll',startMs=1000.,endMs=1000.,allowedDownIntervalMs=[975.,1025.],downSources=[o['id'] for o in objects],sources=[o['id'] for o in objects],controls=[],minimumDistinctFingers=3,extraBeyondTwo=1)
    source=dict(objects=objects,judgments=judgments,timeOriginMs=0.);plan=dict(contacts=contacts,report=dict(judgmentHits=hits,issues=[],sourceIssues=[],warnings=[],timelineAudit=dict(ambiguities=[])),fingerPolicy=dict(certificates=[cert],extraEpisodes=[dict(contact='c2',status='necessary-chord-certified',certificates=['proof'])]))
    evidence=[dict(startMs=float(t),endMs=float(t+250),values=dict(multi_required=1. if t==1000 else 0.,multi=None)) for t in range(0,12000,250)]
    record=dict(evidence=evidence,features=dict(multi=None),quality=dict(usable=False));local=dict(evidence=[dict(e,values=dict(multi=0.),contactIds=[]) for e in evidence],dirtyIntervals=[],unlocalized=[])
    return source,plan,'AudioOffset:0\n-\ntiming(0,120,4);\n',record,local


def control_fixture(duration=5000.,with_down=False):
    s,p,text,r,l=fixture();s['objects']=[];s['judgments']=[];p['contacts']=[];p['report']['judgmentHits']=[];controls=[];n=2 if with_down else 3
    for i in range(n):
        sid='arc'+str(i);cid='held'+str(i);x=i*.6;y=5.5/8.5;finger=['L.index','R.index','L.middle'][i]
        s['objects'].append(dict(id=sid,kind='arc',group=0,timeMs=0.,endMs=duration,point=[x,y],geometry=dict(x0=x,x1=x,y0=1.,y1=1.,curve='s',color=i)))
        p['contacts'].append(dict(id=cid,finger=finger,startMs=0.,endMs=duration,path=[dict(timeMs=0.,point=[x,y]),dict(timeMs=duration,point=[x,y])]))
        for suffix,t in [('first',0.),('last',duration)]:
            jid=sid+'-'+suffix;s['judgments'].append(dict(id=jid,source=sid,timeMs=t,contactWindows=[[t,t]]));p['report']['judgmentHits'].append(dict(judgment=jid,source=sid,contact=cid,timeMs=t))
        controls.append(dict(color=i,sources=[sid],firstJudgment=sid+'-first',lastJudgment=sid+'-last',firstWindows=[[0.,0.]],lastWindows=[[duration,duration]],requiredSpanMs=[0.,duration],noProximityRelease=dict(method='monotone-coordinate-rectangle-lower-bound',intervalMs=[0.,duration],pairs=[])))
    for i,c in enumerate(controls):
        for j in range(n):
            if i!=j:
                a,b=i*.6,j*.6;y=5.5/8.5;c['noProximityRelease']['pairs'].append(dict(sources=['arc'+str(i),'arc'+str(j)],intervalMs=[0.,duration],sourceBoxes=[[a,a,y,y],[b,b,y,y]],minimumDistanceLowerBoundUnits=abs(a-b)*850))
    mid=duration/2;downs=[]
    if with_down:
        sid='fresh';cid='fresh-contact';downs=[sid];s['objects'].append(dict(id=sid,kind='tap',group=0,timeMs=mid,endMs=mid,point=[1.,0.]));s['judgments'].append(dict(id='fresh-judgment',source=sid,timeMs=mid,contactWindows=[[mid-25,mid+25]]))
        p['contacts'].append(dict(id=cid,finger='L.middle',pressSource=sid,startMs=mid,endMs=mid+20,path=[dict(timeMs=mid,point=[1.,0.]),dict(timeMs=mid+20,point=[1.,0.])]))
        p['report']['judgmentHits'].append(dict(judgment='fresh-judgment',source=sid,contact=cid,timeMs=mid))
    cert=dict(id='proof',kind='contiguous-color-control-and-downs',startMs=mid,endMs=mid,allowedDownIntervalMs=[mid-25,mid+25] if with_down else [mid,mid],minimumDistinctFingers=3,extraBeyondTwo=1,downSources=downs,controls=controls,sources=downs+[o['id'] for o in s['objects'] if o['kind']=='arc'])
    p['fingerPolicy']=dict(certificates=[cert],extraEpisodes=[dict(contact='fresh-contact' if with_down else 'held2',status='necessary-control-certified',certificates=['proof'])])
    for e in r['evidence']:e['values']['multi_required']=float(e['startMs']<=mid<e['endMs'])
    return s,p,text,r,l


class MultiEvidenceTest(unittest.TestCase):
    def test_far_time_warning_does_not_block_whole_chart(self):
        s,p,t,r,l=fixture();p['report']['warnings']=[dict(rule='T002',timeMs=9000.)];m=measure(s,p,t,r,l,DEFAULTS)
        self.assertIsNone(m['features']['legacy-frozen']);self.assertEqual(m['availability']['legacy-frozen']['cleanCertificates'],0)
        self.assertGreater(m['features']['localized-risk-gate'],0.);self.assertGreater(m['features'][PRIMARY],0.)

    def test_legacy_developer_clip_uses_the_original_local_measurement(self):
        from arcaea.demands.local_evidence import clip
        s,p,t,r,l=fixture();p['report']['warnings']=[dict(rule='T002',timeMs=9000.)];part=dict(startMs=500.,endMs=1500.)
        m=measure(s,p,t,r,l,DEFAULTS);self.assertEqual(m['aggregate'](part,'legacy-frozen'),clip(l,part,'multi',DEFAULTS))

    def test_near_risk_is_a_stratum_while_hard_issue_stays_unknown(self):
        s,p,t,r,l=fixture();p['report']['warnings']=[dict(rule='T002',timeMs=1000.)];m=measure(s,p,t,r,l,DEFAULTS)
        self.assertIsNone(m['features']['localized-risk-gate']);self.assertGreater(m['features']['localized-hard-gate'],0.);self.assertTrue(m['packets'][0]['riskFlags'])
        p['report']['issues']=[dict(rule='E006',timeMs=1000.)];m=measure(s,p,t,r,l,DEFAULTS);self.assertIsNone(m['features'][PRIMARY])

    def test_unlocalized_hard_failure_is_not_silently_ignored(self):
        s,p,t,r,l=fixture();p['report']['issues']=[dict(rule='unknown')];m=measure(s,p,t,r,l,DEFAULTS);self.assertIsNone(m['features'][PRIMARY])

    def test_missing_duplicate_or_wrong_judgment_is_unknown(self):
        for action in ('missing','duplicate','wrong'):
            s,p,t,r,l=fixture()
            if action=='missing':p['report']['judgmentHits'].pop()
            elif action=='duplicate':p['report']['judgmentHits'].append(copy.deepcopy(p['report']['judgmentHits'][0]))
            else:p['report']['judgmentHits'][0]['judgment']='wrong'
            m=measure(s,p,t,r,l,DEFAULTS);self.assertIsNone(m['features'][PRIMARY]);self.assertFalse(m['packets'][0]['verification']['observed'])

    def test_source_geometry_cannot_be_replaced_by_a_saved_success_label(self):
        s,p,t,r,l=fixture()
        for point in p['contacts'][2]['path']:point['point']=[10.,0.]
        m=measure(s,p,t,r,l,DEFAULTS);self.assertGreater(m['features']['localized-hard-gate'],0.);self.assertIsNone(m['features']['verified-source-gate'])

    def test_distinct_physical_fingers_and_admitted_extra_are_required(self):
        for action in ('same-finger','unadmitted','wrong-count'):
            s,p,t,r,l=fixture()
            if action=='same-finger':p['contacts'][2]['finger']='L.index'
            elif action=='unadmitted':p['fingerPolicy']['extraEpisodes'][0]['status']='unresolved'
            else:p['fingerPolicy']['certificates'][0]['minimumDistinctFingers']=4
            self.assertIsNone(measure(s,p,t,r,l,DEFAULTS)['features'][PRIMARY])

    def test_fresh_press_and_lifetime_are_independently_checked(self):
        for action in ('fresh','lifetime'):
            s,p,t,r,l=fixture()
            if action=='fresh':p['contacts'][2]['pressSource']=None
            else:p['contacts'][2]['endMs']=999.
            self.assertIsNone(measure(s,p,t,r,l,DEFAULTS)['features'][PRIMARY])

    def test_unrelated_motion_does_not_inflate_packet_only_measurement(self):
        s,p,t,r,l=fixture();before=measure(s,p,t,r,l,DEFAULTS)
        p['contacts'].append(dict(id='unrelated',finger='R.ring',startMs=0.,endMs=12000.,path=[dict(timeMs=0.,point=[-5.,0.]),dict(timeMs=12000.,point=[5.,0.])]))
        after=measure(s,p,t,r,l,DEFAULTS)
        self.assertGreater(after['features']['verified-source-gate'],before['features']['verified-source-gate'])
        self.assertAlmostEqual(after['features'][PRIMARY],before['features'][PRIMARY])

    def test_ordinary_neighboring_presses_do_not_become_extra_finger_transition_cost(self):
        s,p,t,r,l=fixture();before=measure(s,p,t,r,l,DEFAULTS)
        p['contacts'].append(dict(id='ordinary',finger='R.index',startMs=1200.,endMs=1220.,path=[dict(timeMs=1200.,point=[.5,0.]),dict(timeMs=1220.,point=[.5,0.])]))
        after=measure(s,p,t,r,l,DEFAULTS);self.assertGreater(after['features']['verified-source-gate'],before['features']['verified-source-gate']);self.assertAlmostEqual(after['features'][PRIMARY],before['features'][PRIMARY])

    def test_partial_certificates_do_not_become_a_zero_padded_whole_point(self):
        s,p,t,r,l=fixture();second=copy.deepcopy(p['fingerPolicy']['certificates'][0]);second.update(id='missing-proof',startMs=9000.,endMs=9000.,allowedDownIntervalMs=[8975.,9025.]);p['fingerPolicy']['certificates'].append(second)
        m=measure(s,p,t,r,l,DEFAULTS);self.assertIsNone(m['features'][PRIMARY]);self.assertEqual(m['availability'][PRIMARY]['cleanCertificates'],1)
        self.assertGreater(m['aggregate'](dict(startMs=500.,endMs=1500.),PRIMARY)['value'],0.)
        self.assertIsNone(m['aggregate'](dict(startMs=8500.,endMs=9500.),PRIMARY)['value'])

    def test_true_two_finger_zero_requires_usable_replay_without_certificates(self):
        s,p,t,r,l=fixture();p['fingerPolicy']['certificates']=[];r['quality']['usable']=True
        self.assertEqual(measure(s,p,t,r,l,DEFAULTS)['features'][PRIMARY],0.)
        r['quality']['usable']=False;self.assertIsNone(measure(s,p,t,r,l,DEFAULTS)['features'][PRIMARY])

    def test_source_count_scope_and_other_missing_features_are_preserved(self):
        s,p,t,r,l=fixture();r['features']['aim']=None;m=measure(s,p,t,r,l,DEFAULTS)
        self.assertGreater(m['features'][PRIMARY],0.);self.assertIsNone(r['features']['aim']);self.assertIsNone(r['features']['multi'])
        p['fingerPolicy']['certificates'][0]['kind']='unmodeled-continuous-lock';self.assertIsNone(measure(s,p,t,r,l,DEFAULTS)['features'][PRIMARY])

    def test_a_discrete_packet_cannot_claim_sustained_occupation(self):
        s,p,t,r,l=fixture();p['fingerPolicy']['certificates'][0]['endMs']=4000.
        m=measure(s,p,t,r,l,DEFAULTS);self.assertIsNone(m['features'][PRIMARY]);self.assertIn('inconsistent-registered-packet-time',m['packets'][0]['verification']['reasons'])

    def test_mirror_hand_swap_and_path_subdivision_preserve_packet_intensity(self):
        s,p,t,r,l=fixture();a=measure(s,p,t,r,l,DEFAULTS);ss=copy.deepcopy(s);pp=copy.deepcopy(p)
        for o in ss['objects']:o['point'][0]=1-o['point'][0]
        for c in pp['contacts']:
            c['finger']=('R.' if c['finger'].startswith('L.') else 'L.')+c['finger'].split('.')[1]
            for q in c['path']:q['point'][0]=1-q['point'][0]
            c['path'].insert(1,dict(timeMs=1010.,point=c['path'][0]['point'].copy()))
        b=measure(ss,pp,t,r,l,DEFAULTS);self.assertAlmostEqual(a['features'][PRIMARY],b['features'][PRIMARY])

    def test_locked_controls_and_one_fresh_press_keep_all_three_required_contacts(self):
        s,p,t,r,l=control_fixture(with_down=True);m=measure(s,p,t,r,l,DEFAULTS);q=m['packets'][0]['verification']
        self.assertTrue(q['observed'],q['reasons']);self.assertEqual(len({h['contact'] for h in q['contacts']}),3);self.assertGreater(m['features'][PRIMARY],0.)

    def test_three_continuous_controls_use_the_proved_overlap_not_a_midpoint(self):
        values=[]
        for duration in (1000.,5000.):
            s,p,t,r,l=control_fixture(duration);m=measure(s,p,t,r,l,DEFAULTS);q=m['packets'][0]['verification'];self.assertTrue(q['observed'],q['reasons']);self.assertEqual(q['effectiveRequiredSpanMs'],[0.,duration])
            self.assertGreater(m['features']['required-interval'],m['features']['verified-source-gate']);values.append(m['features'][PRIMARY])
        self.assertGreater(values[1],values[0])

    def test_broken_control_lifetime_missing_hit_and_false_geometry_stay_unknown(self):
        for change in ('lifetime','hit','release-bound','window'):
            s,p,t,r,l=control_fixture(with_down=True)
            if change=='lifetime':p['contacts'][0]['endMs']=1000.
            elif change=='hit':p['report']['judgmentHits'].pop(1)
            elif change=='window':p['fingerPolicy']['certificates'][0]['controls'][0]['requiredSpanMs'][0]=1.
            else:p['fingerPolicy']['certificates'][0]['controls'][0]['noProximityRelease']['pairs'][0]['minimumDistanceLowerBoundUnits']=1.
            m=measure(s,p,t,r,l,DEFAULTS);self.assertIsNone(m['features'][PRIMARY]);self.assertFalse(m['packets'][0]['verification']['observed'])

    def test_explicit_candidate_parameters_control_measurement(self):
        from arcaea.demands.multi_evidence import PARAMETERS
        s,p,t,r,l=fixture();a=measure(s,p,t,r,l,DEFAULTS);b=measure(s,p,t,r,l,DEFAULTS,dict(PARAMETERS,targetWidth=.25))
        self.assertGreater(b['features'][PRIMARY],a['features'][PRIMARY])


class ErgonomicEvidenceHookTest(unittest.TestCase):
    def test_unused_ergonomic_certificate_does_not_null_clean_two_finger_chart(self):
        s,p,t,r,l=fixture()
        p['contacts']=p['contacts'][:2];p['fingerPolicy']['extraEpisodes']=[]
        p['fingerPolicy']['certificates']=[dict(id='ergo-0',basis='ergonomic',kind='ergonomic-fast-roll',startMs=1000.,endMs=1200.,minimumDistinctFingers=3,extraBeyondTwo=1)]
        p['fingerPolicy']['multiFingerSegments']=[dict(basis='ergonomic',usedInPlan=False,startMs=1000.,endMs=1200.)]
        r['quality']['usable']=True
        m=measure(s,p,t,r,l,DEFAULTS)
        self.assertEqual(m['features'][PRIMARY],0.)
        self.assertEqual(m['availability'][PRIMARY]['totalCertificates'],0)
        self.assertEqual(m['availability'][PRIMARY]['adoptedErgonomicEpisodes'],0)

    def test_adopted_ergonomic_episode_contributes_to_multi_and_respects_hard_gate(self):
        s,p,t,r,l=control_fixture()
        p=copy.deepcopy(p);r['quality']['usable']=True
        p['fingerPolicy']['certificates']=[dict(id='ergo-1',basis='ergonomic',kind='ergonomic-fast-roll',startMs=0.,endMs=5000.,minimumDistinctFingers=3,extraBeyondTwo=1)]
        a,b=p['contacts'][:2]
        a['finger']='L.thumb';b['finger']='L.index'
        p['contacts']=[a,b]
        p['fingerPolicy']['multiFingerSegments']=[dict(basis='ergonomic',usedInPlan=True,startMs=0.,endMs=5000.)]
        m=measure(s,p,t,r,l,DEFAULTS)
        self.assertGreater(m['features'][PRIMARY],0.)
        self.assertIsNone(m['features']['legacy-frozen'])
        # Turning off usedInPlan drops the contribution back to pure two-finger 0.0
        p['fingerPolicy']['multiFingerSegments'][0]['usedInPlan']=False
        self.assertEqual(measure(s,p,t,r,l,DEFAULTS)['features'][PRIMARY],0.)
        # Re-enabling with an overlapping hard issue blocks the episode -> None
        p['fingerPolicy']['multiFingerSegments'][0]['usedInPlan']=True
        p['report']['issues']=[dict(rule='E006',timeMs=1000.)]
        self.assertIsNone(measure(s,p,t,r,l,DEFAULTS)['features'][PRIMARY])



class SourceAdmissionRegressionTests(unittest.TestCase):
    def test_certified_press_admitted_under_covering_ergonomic_certificate(self):
        s,p,t,r,l=fixture();ep=p['fingerPolicy']['extraEpisodes'][0]
        ep.update(certificates=['ergonomic-cover'],admissionSources=['s2'])
        self.assertGreater(measure(s,p,t,r,l,DEFAULTS)['features'][PRIMARY],0.)
        ep['admissionSources']=['unrelated']
        self.assertIsNone(measure(s,p,t,r,l,DEFAULTS)['features'][PRIMARY])
    def test_protection_family_keeps_physical_and_budget_checks(self):
        from arcaea.demands.multi_evidence import verify_packet,PARAMETERS
        from arcaea.demands.entry_control import SourceGeometry,PARAMETERS as G
        s,p,t,r,l=control_fixture(with_down=True);c=p['fingerPolicy']['certificates'][0]
        c.update(kind='protection-budget-excursion-bound',lockedColorCount=2,packetMultiplicities=[1,1,1],separatedPacketCount=3,requiredColoredLifts=3,tokenUpperBound=2)
        g=SourceGeometry(s,t,G)
        self.assertTrue(verify_packet(c,s,p,g,PARAMETERS)['observed'])
        for change in ('budget','hit','finger','span'):
            cc=copy.deepcopy(c);pp=copy.deepcopy(p)
            if change=='budget':cc['requiredColoredLifts']=2
            elif change=='hit':pp['report']['judgmentHits'].pop()
            elif change=='finger':pp['contacts'][-1]['finger']='L.index'
            else:cc['endMs']=6000.
            self.assertFalse(verify_packet(cc,s,pp,g,PARAMETERS)['observed'],change)

if __name__=='__main__':unittest.main()
