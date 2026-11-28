"""Interior input geometry must remain separate from optional extra admission."""
import os,tempfile,unittest
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import patch
from arcaea.app.pipeline import configuration,rule_definitions
from arcaea.common import json_codec as json
from tests.judgment.test_source import chart,engine
from tests.execution.test_schedule import contact


@contextmanager
def configured(diagnostic=False,global_orientation=False):
    with tempfile.TemporaryDirectory() as tmp:
        folder=Path(tmp);decks=rule_definitions();search=decks['execution.json']['search']
        search['roleOptimization']['frozenCertifiedExtras'].update(enabled=True,diagnosticOnly=dict(enabled=diagnostic))
        search['roleOptimization']['globalOrientation']['enabled']=global_orientation
        search['postPlacement']['enabled']=True
        search['postPlacement']['frozenCertifiedExtras'].update(enabled=True,diagnosticOnly=dict(enabled=diagnostic))
        for name,deck in decks.items():(folder/name).write_text(json.dumps(deck))
        file=folder/'profile.json';file.write_text(json.dumps(dict(configuration(),rules=str(folder))))
        with patch.dict(os.environ,ANALYZER_CONFIG=str(file)):yield


class FrozenPositionTest(unittest.TestCase):
    def fixture(self,optional=False,zero=False,auxiliary=False,mirror=False,shift=0,reverse=False,competition=False):
        lane=lambda k:5-k if mirror else k;x=.75 if mirror else .25
        notes=[f'({shift},{lane(k)});' for k in (1,2,4)]
        for i in range(24):
            t=shift+1000+i*84
            if i%4<2:notes.append(f'arc({t},{t+1},{x},{x},s,1,1,0,none,{"designant" if zero and i==0 else "true"})[arctap({t})];')
            else:notes.append(f'({t},{lane(2)});')
        if optional:notes.append(f'({shift+6000},{lane(2)});')
        if competition:notes += [f'arc({shift+5000},{shift+5001},{x},{x},s,.3,.3,0,none,true)[arctap({shift+5000})];',f'({shift+5000},{lane(2)});']
        if auxiliary:notes.append(f'timinggroup(noinput){{arc({shift+800},{shift+5000},100,100,s,1,1,1,none,false);}};')
        text=chart(''.join(reversed(notes) if reverse else notes));s=engine('judgment',text);cs=[]
        for o in s['objects']:
            if o['auxiliary'] or o['kind'] not in ('tap','sky'):continue
            t=o['timeMs'];point=o['point']
            if t==0:
                f='L.index' if point[0]==(1.25 if mirror else -.25) else 'L.middle' if point[0]==x else 'R.index'
            elif t==5000:f='L.index' if o['kind']=='sky' else 'R.index'
            elif t>=6000:f='L.middle'
            else:f='L.index' if round((t-1000)/84)%4<2 else 'R.index'
            if mirror:f=('R.' if f[0]=='L' else 'L.')+f.split('.')[1]
            entry=t+(-1 if o['kind']=='sky' else 1) if t==5000 else t
            c=contact(len(cs),f,entry,entry+8,point,o['id']);c['sources']=[o['id']];cs.append(c)
        return text,s,dict(format='execution-plan/2',contacts=cs)

    def test_actual_interior_geometry_makes_normal_alternation_cheaper_without_weight_changes(self):
        text,source,seed=self.fixture(zero=True);before=engine('check',text,plan=seed)
        with configured():
            baseline=engine('roles',text,plan=seed);after=engine('positions',text,plan=seed)
        self.assertEqual(after['positionOptimization']['status'],'repositioned')
        self.assertEqual(after['report'],before['report']);self.assertEqual(after['fingerPolicy'],before['fingerPolicy'])
        self.assertLess(after['measurements']['cost']['total'],baseline['measurements']['cost']['total'])
        ordinary=sorted((c for c in after['contacts'] if 1000<=c['startMs']<6000),key=lambda c:c['startMs'])
        self.assertTrue(all(a['finger']!=b['finger'] for a,b in zip(ordinary,ordinary[1:])))
        for old,new in zip(seed['contacts'],after['contacts']):
            if old['startMs']==0:self.assertEqual(new,old)
        ys={round(c['path'][0]['point'][1],6) for c in ordinary}
        self.assertEqual(ys,{round((1+4.5*.4)/8.5-2*(2.5/8.5)*.1,6),round(550/850-2.5/8.5+2*(2.5/8.5)*.1,6)})
        self.assertEqual(len(after['report']['judgmentHits']),len(source['judgments']))
        self.assertEqual(after['measurements']['sourceJudgments'],after['measurements']['scoreCount']+1)
        self.assertEqual(engine('check',text,plan=after)['report'],after['report'])

    def test_optional_extra_remains_a_frozen_unaccepted_diagnostic(self):
        text,_,seed=self.fixture(optional=True);before=engine('check',text,plan=seed)
        with configured(diagnostic=True):after=engine('positions',text,plan=seed)
        self.assertEqual(after['positionOptimization']['status'],'repositioned')
        self.assertEqual(after['fingerPolicy'],before['fingerPolicy']);self.assertFalse(after['fingerPolicy']['accepted'])
        self.assertTrue(after['positionOptimization']['diagnosticOnly'])
        for old,new in zip(seed['contacts'],after['contacts']):
            if 'index' not in old['finger']:self.assertEqual(old,new)
        with configured(diagnostic=False):refused=engine('positions',text,plan=seed)
        self.assertEqual(refused['positionOptimization']['reason'],'extra-finger-necessity-or-boundary-unresolved')

    def test_auxiliary_noinput_geometry_blocks_the_ordinary_target_changes(self):
        text,_,seed=self.fixture(auxiliary=True)
        with configured():after=engine('positions',text,plan=seed)
        self.assertEqual(after['positionOptimization']['reason'],'no-isolated-discrete-targets')
        for old,new in zip(seed['contacts'],after['contacts']):self.assertEqual(old['path'],new['path'])

    def test_mirror_shift_and_equivalent_event_order_preserve_geometry_and_cost(self):
        values=[]
        for kw in ({},dict(mirror=True,shift=3000),dict(reverse=True)):
            text,_,seed=self.fixture(optional=True,zero=True,**kw)
            with configured(diagnostic=True):after=engine('positions',text,plan=seed)
            self.assertEqual(after['positionOptimization']['status'],'repositioned')
            self.assertFalse(after['fingerPolicy']['accepted'])
            values.append((after['measurements']['cost']['total'],after['measurements']['tail2s']))
        for value in values[1:]:
            for a,b in zip(value,values[0]):self.assertAlmostEqual(a,b,places=8)

    def test_actual_consumption_owns_targets_even_when_all_press_claims_are_forged(self):
        text,_,seed=self.fixture()
        for c in seed['contacts']:c['pressSource']='not-a-real-source'
        before=engine('check',text,plan=seed)
        with configured():after=engine('positions',text,plan=seed)
        self.assertEqual(after['positionOptimization']['status'],'repositioned')
        self.assertEqual(after['report'],before['report'])

    def test_coupled_ground_low_sky_packet_keeps_its_complete_input_geometry(self):
        text,_,seed=self.fixture(competition=True);before=engine('check',text,plan=seed)
        self.assertEqual(before['report']['status'],'valid')
        with configured():after=engine('positions',text,plan=seed)
        self.assertEqual(after['positionOptimization']['status'],'repositioned')
        self.assertEqual(after['report'],before['report'])
        for old,new in zip(seed['contacts'],after['contacts']):
            if 4990<old['startMs']<5010:self.assertEqual(new['path'],old['path'])
