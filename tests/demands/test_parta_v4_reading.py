import copy,unittest
import numpy as np
from arcaea.demands.parta_v4_reading import dropped_heads,decoys,readability,DEDASH,DECOY,rate

def arc(i,t=0,end=500,x=0.,to=0.,color=0):
 return dict(id=str(i),kind='arc',timeMs=t,endMs=end,auxiliary=False,geometry=dict(x0=x,x1=to,y0=1.,y1=1.,color=color,curve='s'))
def source(objects):return dict(objects=objects,connections=[],timeOriginMs=0)
class ReadingTests(unittest.TestCase):
 def test_fragments_merge_jump_and_color_stay_separate(self):
  s=source([arc(0),arc(1,600,700),arc(2,800,900,1,1),arc(3,600,700,color=1)])
  self.assertEqual(dropped_heads(s,dict(gap=200,distance=.18)),['1'])
  self.assertEqual(dropped_heads(s,dict(gap=200,speed=2)),['1'])
 def test_speed_reachability(self):
  s=source([arc(0),arc(1,700,800,.3,.3)])
  self.assertEqual(dropped_heads(s,dict(gap=200,speed=2)),['1'])
  self.assertEqual(dropped_heads(s,dict(gap=200,speed=1)),[])
 def test_decoy_and_guidance(self):
  p=dict(margin=0,window=1000,distance=.15,sameSide=False)
  self.assertEqual(len(decoys(source([arc(0,x=.8,to=.8)]),p)),1)
  self.assertEqual(decoys(source([arc(0,x=.2,to=.9)]),p),[]) # single sweeping arc zero
  self.assertEqual(decoys(source([arc(0,x=.9,to=.1)]),p),[]) # wrong-side start also neutral when sweeping
  self.assertEqual(len(decoys(source([arc(0,0,500,.1,.8),arc(1,600,800,.8,.8)]),p)),0)
 def test_lone_slow_straight_all_zero(self):
  s=source([arc(0,0,10000,.1,.9)])
  for v in readability(s,np.arange(250,10500,250)).values():self.assertTrue(np.all(v==0))
 def test_mirror_translation_bpm_notation(self):
  s=source([arc(0,0,500,.1,.9),arc(1,600,1000,.8,.1,1),arc(2,1200,2000,.7,.8)])
  ends=np.arange(250,2500,250);mir=copy.deepcopy(s)
  for o in mir['objects']:
   g=o['geometry'];g['x0']=1-g['x0'];g['x1']=1-g['x1'];g['color']=1-g['color'];o['onsetBpm']=600
  for p in DEDASH:self.assertEqual(dropped_heads(s,p),dropped_heads(mir,p))
  for p in DECOY:np.testing.assert_allclose(decoys(s,p),decoys(mir,p),atol=1e-12)
  a=readability(s,ends);b=readability(mir,ends)
  for k in a:np.testing.assert_allclose(a[k],b[k],atol=1e-12)
  shifted=copy.deepcopy(s)
  for o in shifted['objects']:o['timeMs']+=12345;o['endMs']+=12345
  for p in DEDASH:self.assertEqual(dropped_heads(s,p),dropped_heads(shifted,p))
  for p in DECOY:
   np.testing.assert_allclose(rate([t for t,w in decoys(s,p)],ends),rate([t for t,w in decoys(shifted,p)],ends+12345))
  for k,v in readability(shifted,ends+12345).items():np.testing.assert_allclose(a[k],v)
 def test_crossing_and_overlap_positive(self):
  a=readability(source([arc(0,0,1000,.1,.9),arc(1,0,1000,.9,.1,1)]),np.arange(250,2000,250))
  self.assertGreater(a['arc_overlap'].sum(),0)
 def test_cached_musical_rhythm_equals_canonical(self):
  from arcaea.demands.parta_v4_reading import musical_unique,musical_rhythm
  rng=np.random.default_rng(22)
  for n in range(5):
   times=np.cumsum(rng.choice([2,100,200,250,333,500,800,4000],size=100));anchors=[dict(time=0,bpm=120,beat=0),dict(time=20000,bpm=140,beat=40)];ends=np.arange(0,times[-1]+250,250)
   np.testing.assert_allclose(musical_unique(times,anchors,ends),musical_rhythm(times,anchors,ends),rtol=0,atol=1e-12)
 def test_full_measurement_invariance_and_core_color_removal(self):
  from arcaea.demands.parta_v4_reading import measure
  s=source([arc(0,0,500,.1,.9),arc(1,600,1000,.8,.1,1),arc(2,1200,2000,.7,.8)])
  rec=dict(features={},presentation={},evidence=[dict(startMs=t,endMs=t+250,values={}) for t in range(0,4000,250)])
  spec=dict(windowSeconds=2,tailFraction=.2,minimumSupportSeconds=4)
  facts=dict(executionSearchUsed=False,reading=dict(visual=dict(perNote=[dict(time=100,group=0,clearLeadMs=500)]),lateRows=[dict(time=100,group=0,slow=0,sv=0)],colorSideRows=[dict(time=0,end=4000,conflict=10)]))
  rhythm=dict(rhythm=dict(pattern=dict(tempo=dict(anchors=[dict(time=0,bpm=120,beat=0)]))))
  a,_,_=measure(s,rec,spec,facts,rhythm);self.assertEqual(a['reading_core'],0.)
  mir=copy.deepcopy(s)
  for o in mir['objects']:
   g=o['geometry'];g['x0']=1-g['x0'];g['x1']=1-g['x1'];g['color']=1-g['color'];o['onsetBpm']=900
  b,_,_=measure(mir,rec,spec,facts,rhythm)
  for k in a:self.assertAlmostEqual(a[k],b[k],places=12)
  shifted=copy.deepcopy(s);r2=copy.deepcopy(rec);f2=copy.deepcopy(facts);rh2=copy.deepcopy(rhythm)
  for o in shifted['objects']:o['timeMs']+=5678;o['endMs']+=5678
  for e in r2['evidence']:e['startMs']+=5678;e['endMs']+=5678
  f2['reading']['visual']['perNote'][0]['time']+=5678;f2['reading']['lateRows'][0]['time']+=5678;rh2['rhythm']['pattern']['tempo']['anchors'][0]['time']=5678
  c,_,_=measure(shifted,r2,spec,f2,rh2)
  for k in a:self.assertAlmostEqual(a[k],c[k],places=12)

 def test_crossing_exactly_at_sample_vertex_counts_once(self):
  blue=arc(0,0,1000,.1,.9);red=arc(1,0,1000,.1,.9,1)
  blue['geometry'].update(y0=0,y1=1);red['geometry'].update(y0=1,y1=0)
  curves=readability(source([blue,red]),np.arange(250,2000,250))
  self.assertGreater(curves['arc_crossing'].sum(),0.)
  self.assertLessEqual(curves['arc_crossing'].max(),.5)
 def test_aff_trace_guides_including_visible_noinput(self):
  from arcaea.demands.parta_v4_reading import aff_context
  s=source([arc(0,600,800,.8,.8)]);p=DECOY[0]
  self.assertEqual(len(decoys(s,p)),1)
  for group in ('','noinput'):
   text='-\ntiming(0,120,4);timinggroup('+group+'){arc(0,500,.1,.8,s,1,1,0,none,true);};'
   enriched=aff_context(s,text,120)
   self.assertEqual(decoys(enriched,p),[])
  hidden=aff_context(s,'-\ntiminggroup(hidegroup){arc(0,500,.1,.8,s,1,1,0,none,true);};',120)
  self.assertEqual(len(decoys(hidden,p)),1)
 def test_projected_visibility_and_clearlead_invariance(self):
  from arcaea.demands.parta_v4_reading import projected_readability,native_arc_visibility
  blue=arc(0,0,1000,.1,.9);red=arc(1,0,1000,.1,.9,1);blue['geometry'].update(y0=0,y1=1);red['geometry'].update(y0=1,y1=0)
  s=source([blue,red]);facts=dict(reading=dict(visual=dict(rootScroll=[dict(time=0,rate=1)],perNote=[dict(kind='arc',time=0,clearLeadMs=100)])))
  ends=np.arange(-1000,1000,250);a=projected_readability(s,facts,ends);self.assertGreater(a['arc_screen_overlap'].sum(),0)
  lone=projected_readability(source([blue]),facts,ends)
  for v in lone.values():self.assertTrue(np.all(v==0))
  mir=copy.deepcopy(s)
  for o in mir['objects']:o['geometry']['x0']=1-o['geometry']['x0'];o['geometry']['x1']=1-o['geometry']['x1'];o['geometry']['color']=1-o['geometry']['color']
  b=projected_readability(mir,facts,ends)
  for k in a:np.testing.assert_allclose(a[k],b[k])
  shifted=copy.deepcopy(s);f2=copy.deepcopy(facts)
  for o in shifted['objects']:o['timeMs']+=4567;o['endMs']+=4567
  f2['reading']['visual']['rootScroll'][0]['time']+=4567;f2['reading']['visual']['perNote'][0]['time']+=4567
  for k,v in projected_readability(shifted,f2,ends+4567).items():np.testing.assert_allclose(a[k],v)
  np.testing.assert_allclose(native_arc_visibility(facts,ends),native_arc_visibility(f2,ends+4567))
 def test_real_bpm_and_beat_notation_scaling(self):
  from arcaea.demands.parta_v4_reading import rhythm_unit,musical_unique
  objects=[dict(id=str(i),kind='tap',timeMs=float(t),endMs=float(t),point=[.1,0]) for i,t in enumerate(np.cumsum([100,500,333,167,500,250,250]*9))];s=source(objects);anchors=[dict(time=0,bpm=120.,beat=0.),dict(time=10000,bpm=180.,beat=20.)];ends=np.arange(250,30000,250)
  unit,onsets=rhythm_unit(s,anchors);expected=musical_unique(onsets,unit,ends)
  for scale in (2,3,1.5):
   scaled=[dict(a,bpm=a['bpm']*scale,beat=a['beat']*scale) for a in anchors];unit2,times=rhythm_unit(s,scaled)
   np.testing.assert_allclose(musical_unique(times,unit2,ends),expected,rtol=0,atol=1e-12)
 def test_strict_continuation_rejects_fresh_head_early_press(self):
  from arcaea.demands.parta_v4_reading import strict_dedash_agreement
  s=source([arc(0,0,500),arc(1,600,800)]);p=dict(gap=200,distance=.18)
  early=dict(contacts=[dict(id='c',startMs=580,endMs=800)],report=dict(judgmentHits=[dict(source='1',contact='c',timeMs=590)]))
  self.assertEqual(strict_dedash_agreement(s,early,p,['1'])['strictAlreadyHeld'],0)
  continuous=dict(contacts=[dict(id='c',startMs=0,endMs=800)],report=dict(judgmentHits=[dict(source='0',contact='c',timeMs=400),dict(source='1',contact='c',timeMs=600)]))
  self.assertEqual(strict_dedash_agreement(s,continuous,p,['1'])['strictAlreadyHeld'],1)

 def test_hidden_clearlead_requires_actual_occlusion(self):
  from arcaea.demands.parta_v4_reading import native_arc_visibility
  f=dict(reading=dict(visual=dict(perNote=[dict(kind='arc',time=500,clearLeadMs=100,occludedFraction=0)])))
  ends=np.arange(250,3000,250);self.assertTrue(np.all(native_arc_visibility(f,ends)==0))
  f['reading']['visual']['perNote'][0]['occludedFraction']=.2
  self.assertGreater(native_arc_visibility(f,ends).sum(),0)
 def test_projected_aff_group_bpm_notation_scaling(self):
  from arcaea.demands.parta_v4_reading import aff_context,projected_readability
  blue=arc(0,0,1000,.1,.9);red=arc(1,0,1000,.9,.1,1);blue['group']=0;red['group']=1;s=source([blue,red]);facts=dict(reading=dict(visual=dict(rootScroll=[],perNote=[])))
  ends=np.arange(-1000,2000,250)
  def with_bpm(k):return aff_context(s,f'-\ntiming(0,{120*k},4);timinggroup(){{timing(0,{60*k},4);}};',120*k)
  reference=projected_readability(with_bpm(1),facts,ends)
  for k in (2,3,1.5):
   for name,v in projected_readability(with_bpm(k),facts,ends).items():np.testing.assert_allclose(v,reference[name])
