"""Run isolated AFF reading study, resumably, on the 610 development rows."""
import argparse,copy,gzip,json,os,time
from pathlib import Path
import numpy as np
from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.model.independent import read,write_gz
from arcaea.model.recompute_728 import artifact
from arcaea.model.parta_cv import rows,base_features,evaluate,paired
from arcaea.app.pipeline import native
from arcaea.demands.parta_v4_reading import DEDASH,DECOY,dedash_name,decoy_name,measure,readability,tail,native_arc_visibility,projected_readability,aff_context,decoys,rate,rhythm_unit,musical_unique,dropped_heads,strict_dedash_agreement
OUT=ROOT/'runs/parta-v4-studies/reading';REPORT=ROOT/'docs/benchmarks/parta-v4-reading.json'

def prepare():
 OUT.mkdir(parents=True,exist_ok=True)
 protocol=dict(format='parta-v4-reading/1',status='predeclared',dedashGrid=DEDASH,decoyGrid=DECOY,readability=['arc_crossing','arc_overlap','arc_turn','arc_hidden'],fixedReadingFormula='reading_core + decoy_m0.0_w1000_d0.15_s0 + crossing + overlap + turns + hidden; one recognition unit per event/s',selection='Five seeds of grouped eight-fold shared ridge; select by community MAE then official-only MAE; paired CIs vs baseline; no improvement claim if CI covers zero',sealedRead=False,productionChanged=False,measurement='Source AFF only; B used solely for dropped-head validation',ridgeBaseline='13 columns from parta_cv.base_features, includes endurance; distinct from production 12-column fit',units='All event curves physical events/s in trailing 2s; turns weighted angle/pi. Quarter-second existing evidence grid; Tail .2 minimum 4s. Reading-core dimensionless native load.',projectionLimit='Sampled authored x/y path intersections in 2s temporal co-visibility approximation; no actual depth sorting, official renderer or exact camera projection.',rhythm='Existing musical_rhythm using native aff-rhythm musical-tempo anchors; not the raw onset BPM proxy.',guidance='Playable Source arcs and any Source trace geometry; trace objects absent from Source cannot provide guidance.',confidence='Shared paired bootstrap resamples charts, not song groups; selection intervals unadjusted for multiple comparisons and reused folds.')
 protocol['additionalPredeclaredCandidates']=['arc_hidden_clearlead','arc_screen_crossing','arc_screen_overlap','reading_v4_screen'];protocol['screenProjection']='reading.cpp fixed camera; rootScroll integral; four subdivisions in 2s view at later-head minus1s; nonroot group SV approximated by root, no camera animations'
 if not REPORT.exists():atomic_json(REPORT,protocol)
 return protocol

def extract(limit=0,shard=0,shards=1):
 protocol=prepare();guard_resources();atomic_json(OUT/('process-'+str(shard)+'.json'),dict(pid=os.getpid(),pgid=os.getpgid(0),start=time.time()))
 rs=rows();brun=read(ROOT/'runs/goal-b-728-integrated/manifest.json');brows={r['id']:r for r in brun['rows']};corpus={r['id']:r for r in read(ROOT/'data/corpus.json')};parent=read(ROOT/'runs/a-coordination-irregular-retrain/model.json');completed=0
 for n,r in enumerate(rs):
  if n%shards!=shard:continue
  slug=r['id'].replace(':','--');target=OUT/'frames'/(slug+'.json.gz')
  if target.exists():continue
  if limit and completed>=limit:break
  guard_resources();start=time.monotonic();s=artifact(brun,brows[r['id']],'judgment');record=read(ROOT/'runs/a-coordination-irregular-retrain/features'/(slug+'.json.gz'))
  facts=[]
  for kind in ('aff-reading','aff-rhythm'):
   p=OUT/'native'/(slug+'-'+kind+'.json.gz')
   if not p.exists():write_gz(p,native(kind,corpus[r['id']]['path'],work=OUT/('native-workers-'+str(shard)),timeout=180))
   facts.append(read(p))
  values,curves,dropped=measure(s,record,parent['formulas'],*facts,text=Path(corpus[r['id']]['path']).read_text())
  # Execution plans are kept out of measurement, read only AFTER measurement.
  plan=artifact(brun,brows[r['id']],'execution');contacts={c['id']:c for c in plan['contacts']};hits={}
  for h in plan['report']['judgmentHits']:
   if h['source'] not in hits or h['timeMs']<hits[h['source']]['timeMs']:hits[h['source']]=h
  byid={o['id']:o for o in s['objects']};agreement={}
  for k,ids in dropped.items():
   known=[sid for sid in ids if sid in hits and hits[sid]['contact'] in contacts]
   held=sum(contacts[hits[sid]['contact']]['startMs']<byid[sid]['timeMs']-2 for sid in known)
   agreement[k]=dict(dropped=len(ids),resolved=len(known),alreadyHeld=held)
  write_gz(target,dict(chartId=r['id'],features=values,curves=curves,frameEdges=[[e['startMs'],e['endMs']] for e in record['evidence']],dedashAgreement=agreement,seconds=time.monotonic()-start))
  completed+=1;print(n+1,r['id'],round(time.monotonic()-start,3),flush=True)
 if all((OUT/'frames'/(r['id'].replace(':','--')+'.json.gz')).exists() for r in rs):
  data={r['id']:read(OUT/'frames'/(r['id'].replace(':','--')+'.json.gz'))['features'] for r in rs};definitions={k:('duration-tail of '+k+'; see predeclared report') for k in next(iter(data.values()))}
  atomic_json(OUT/'features.json',dict(format='parta-v4-features/1',study='reading',status='provisional',recommendedReplacements={},features=data,definitions=definitions))
 return protocol

def refresh_readability(shard=0,shards=1,until=0):
 # Final pass also handles any pre-vertex-fix pilot caches before evaluation.
 brun=read(ROOT/'runs/goal-b-728-integrated/manifest.json');brows={r['id']:r for r in brun['rows']};corpus={r['id']:r for r in read(ROOT/'data/corpus.json')};cache=read(OUT/'features.json') if (OUT/'features.json').exists() else dict(format='parta-v4-features/1',study='reading',status='provisional',recommendedReplacements={},features={},definitions={})
 for index,r in enumerate(rows()):
  if index%shards!=shard:continue
  if until and index>=until:break
  path=OUT/'frames'/(r['id'].replace(':','--')+'.json.gz');record=read(path)
  if record.get('readabilityRevision')==4:
   cache['features'][r['id']]=record['features'];continue
  guard_resources();source=artifact(brun,brows[r['id']],'judgment');ends=np.array([b-source.get('timeOriginMs',0) for a,b in record['frameEdges']]);seconds=np.array([(b-a)/1000 for a,b in record['frameEdges']])
  facts=read(OUT/'native'/(r['id'].replace(':','--')+'-aff-reading.json.gz'));source=aff_context(source,Path(corpus[r['id']]['path']).read_text(),facts['reading']['visual']['baseBpm']);curves=readability(source,ends);curves.update(projected_readability(source,facts,ends));curves['arc_hidden_clearlead']=native_arc_visibility(facts,ends)
  anchors,onsets=rhythm_unit(source,read(OUT/'native'/(r['id'].replace(':','--')+'-aff-rhythm.json.gz'))['rhythm']['pattern']['tempo']['anchors']);rhycache={};drops_by_name={};incoming={c['to'] for c in source.get('connections',[])};onset_objects=[o for o in source['objects'] if not o.get('auxiliary',False) and (o['kind'] in ('tap','sky','hold') or o['kind']=='arc' and o['id'] not in incoming)]
  for p in DEDASH:
   drop=set(dropped_heads(source,p));drops_by_name[dedash_name(p)]=drop;key=tuple(sorted(drop))
   if key not in rhycache:rhycache[key]=musical_unique([o['timeMs'] for o in onset_objects if o['id'] not in drop],anchors,ends)
   name='rhythm_dedash_'+dedash_name(p);record['curves'][name]=rhycache[key].tolist();record['features'][name]=tail(rhycache[key],seconds,.2,4.)
  control=musical_unique(onsets,anchors,ends);record['curves']['rhythm_control']=control.tolist();record['features']['rhythm_control']=tail(control,seconds,.2,4.)
  for p in DECOY:
   events=decoys(source,p);curve=rate([t for t,w in events],ends);name='decoy_'+decoy_name(p);record['curves'][name]=curve.tolist();record['features'][name]=tail(curve,seconds,.2,4.)
  for k,v in curves.items():record['curves'][k]=v.tolist();record['features'][k]=tail(v,seconds,.2,4.)
  combined=np.array(record['curves']['reading_core'])+np.array(record['curves']['decoy_'+decoy_name(DECOY[0])])+sum(curves[k] for k in ('arc_crossing','arc_overlap','arc_turn','arc_hidden'));record['curves']['reading_v4']=combined.tolist();record['features']['reading_v4']=tail(combined,seconds,.2,4.);screen=np.array(record['curves']['reading_core'])+np.array(record['curves']['decoy_'+decoy_name(DECOY[0])])+curves['arc_screen_crossing']+curves['arc_screen_overlap']+curves['arc_turn']+curves['arc_hidden_clearlead'];record['curves']['reading_v4_screen']=screen.tolist();record['features']['reading_v4_screen']=tail(screen,seconds,.2,4.);record['readabilityRevision']=4;plan=artifact(brun,brows[r['id']],'execution')
  for p in DEDASH:record['dedashAgreement'][dedash_name(p)].update(strict_dedash_agreement(source,plan,p,drops_by_name[dedash_name(p)]))
  write_gz(path,record);cache['features'][r['id']]=record['features']
  if (index+1)%25==0:print('Refreshed',index+1,flush=True)
 cache['definitions'].update({k:'duration Tail .2/4s; see report definition and limitations' for k in next(iter(cache['features'].values()))});
 if shards==1:atomic_json(OUT/'features.json',cache)

def evaluation():
 refresh_readability()
 report=read(REPORT);atomic_json(OUT/'predeclared-protocol.json',report);features=read(OUT/'features.json')['features'];base=base_features();ref=evaluate(base);results=[];predictions={}
 def run(name,replace=None,extra=()):
  vectors={cid:dict(v) for cid,v in base.items()}
  for cid,v in vectors.items():
   for dst,src in (replace or {}).items():v[dst]=features[cid][src]
   for src in extra:v[src]=features[cid][src]
  pred=evaluate(vectors);predictions[name]=pred;ci=paired(ref,pred)
  item=dict(name=name,replacements=replace or {},extra=list(extra),communityMAE=pred['communityMAE'],officialOnlyMAE=pred['officialOnlyMAE'],paired=ci,claim='No demonstrated improvement' if ci['community']['ci95'][1]>=0 and ci['officialOnly']['ci95'][1]>=0 else 'Screening evidence for lower error in at least one target; unadjusted selection')
  results.append(item);atomic_json(OUT/'evaluation-progress.json',results);return item
 for p in DEDASH:
  name=dedash_name(p);run('dedash_'+name,dict(density='density_dedash_'+name,rhythm='rhythm_dedash_'+name))
 run('rhythm_control',dict(rhythm='rhythm_control'));run('reading_core',dict(reading='reading_core'))
 for p in DECOY:run('decoy_'+decoy_name(p),extra=['decoy_'+decoy_name(p)])
 for k in ('arc_crossing','arc_overlap','arc_turn','arc_hidden','arc_hidden_clearlead','arc_screen_crossing','arc_screen_overlap'):run(k,extra=[k])
 run('reading_v4',dict(reading='reading_v4'));run('reading_v4_screen',dict(reading='reading_v4_screen'))
 run('reading_separate',dict(reading='reading_core'),['decoy_'+decoy_name(DECOY[0]),'arc_crossing','arc_overlap','arc_turn','arc_hidden'])
 bestdash=min((v for v in results if v['name'].startswith('dedash_')),key=lambda v:(v['communityMAE'],v['officialOnlyMAE']))
 bestdecoy=min((v for v in results if v['name'].startswith('decoy_')),key=lambda v:(v['communityMAE'],v['officialOnlyMAE']))
 readbest=min((v for v in results if v['name'] in ('reading_v4','reading_v4_screen','reading_separate','reading_core','arc_crossing','arc_overlap','arc_turn','arc_hidden','arc_hidden_clearlead','arc_screen_crossing','arc_screen_overlap') or v is bestdecoy),key=lambda v:(v['communityMAE'],v['officialOnlyMAE']))
 combo=dict(bestdash['replacements']);combo.update(readbest['replacements']);run('screened_best_combination',combo,readbest['extra'])
 # Hand-off aliases chosen only by full grouped CV, not named charts.
 dname=bestdash['name'][7:];run('selected_dedash_density_only',dict(density='density_dedash_'+dname));run('selected_dedash_rhythm_only',dict(rhythm='rhythm_dedash_'+dname))
 for cid,f in features.items():
  f['density_dedash']=f['density_dedash_'+dname];f['rhythm_dedash']=f['rhythm_dedash_'+dname]
  path=OUT/'frames'/(cid.replace(':','--')+'.json.gz');frame=read(path)
  for axis in ('density','rhythm'):frame['curves'][axis+'_dedash']=frame['curves'][axis+'_dedash_'+dname];frame['features'][axis+'_dedash']=f[axis+'_dedash']
  write_gz(path,frame)
 for item in results:
  if item['name'].startswith('dedash_'):item['pairedVsRhythmControl']=paired(predictions['rhythm_control'],predictions[item['name']])
 artifactfile=read(OUT/'features.json');artifactfile['features']=features;artifactfile['definitions'].update(density_dedash='CV-selected alias '+dname,rhythm_dedash='CV-selected alias '+dname);artifactfile['status']='complete';artifactfile['recommendedReplacements']={};artifactfile['selectedAdditions']=[];artifactfile['additionRoles']={};artifactfile['mandatoryTogether']=False;artifactfile['featureRoles']={k:'base' if k.startswith('density_') else 'rhythm' if k.startswith('rhythm_') else 'reading' for k in artifactfile['definitions']}
 eligible=[v for v in results if (v['communityMAE']<ref['communityMAE'] or v['officialOnlyMAE']<ref['officialOnlyMAE']) and any(v['paired'][target]['ci95'][1]<0 for target in ('community','officialOnly'))]
 selected=min(eligible,key=lambda v:(v['communityMAE'],v['officialOnlyMAE'])) if eligible else None
 if selected:
  artifactfile.update(recommendedReplacements=selected['replacements'],selectedAdditions=selected['extra'],additionRoles={k:'reading' for k in selected['extra']},mandatoryTogether=True,selectedProfile=dict(selected,scope='Exploratory complete profile for production-comparable CV, not deployment'))
 songlist=read(Path('/home/liptp/sjq/arcaea-b50/build/aff-research/current/songlist/songlist'))['songs'];titles={}
 for song in songlist:
  title=song.get('title_localized',{}).get('en',song['id'])
  for diff in song.get('difficulties',[]):
   suffix={0:'past',1:'present',2:'future',3:'beyond',4:'eternal'}.get(diff.get('ratingClass'))
   if suffix:titles[song['id']+':'+suffix]=diff.get('title_localized',{}).get('en',title)
 audit=[];wanted=('red and blue','hiiro gekka','gimme da blood','kissing lucifer','felis','g e n g a o z o','temptation','world ender')
 for cid in features:
  title=titles.get(cid,cid)
  if cid not in ('redandblue:future','redandblue:beyond','hiirogekka:future','gimmedablood:future','kissinglucifer:future','felis:future','gengaozo:future','temptation:future','worldender:beyond'):continue
  fs=features[cid];audit.append(dict(chartId=cid,title=title,measures={k:dict(value=fs[k],visibility='proxy-positive-not-human-confirmed' if fs[k]>0 else 'zero-not-visible-in-this-measure',percentile=float(np.mean([f[k]<=fs[k] for f in features.values()])*100)) for k in sorted(fs)}))
 agreement={}
 for r in rows():
  f=read(OUT/'frames'/(r['id'].replace(':','--')+'.json.gz'))
  for name,a in f['dedashAgreement'].items():
   totals=agreement.setdefault(name,dict(dropped=0,resolved=0,alreadyHeld=0))
   for k,v in a.items():totals[k]=totals.get(k,0)+v
 for a in agreement.values():
  a['agreementRate']=a['alreadyHeld']/a['resolved'] if a['resolved'] else None;a['strictAgreementRate']=a.get('strictAlreadyHeld',0)/a['strictResolved'] if a.get('strictResolved') else None
 report.update(status='complete',charts=610,softwareTests=15,selectedProfile=artifactfile.get('selectedProfile'),recommendedReplacements=artifactfile['recommendedReplacements'],folds=8,foldSeeds=list(range(5)),ridgeLambda=3.,bootstrapSamples=5000,exactFiles=['src/arcaea/demands/parta_v4_reading.py','src/arcaea/model/parta_v4_reading_study.py','tests/demands/test_parta_v4_reading.py','docs/benchmarks/parta-v4-reading.json','runs/parta-v4-studies/reading/features.json'],featureCount=len(next(iter(features.values()))),densityDropSummary=dict(atLeastHalf=sum(base[c]['density']-f['density_dedash']>=.5 for c,f in features.items()),atLeastOne=sum(base[c]['density']-f['density_dedash']>=1 for c,f in features.items()),maximum=max(base[c]['density']-f['density_dedash'] for c,f in features.items())),constructAuditMissing=[cid for cid in ('redandblue:future','redandblue:beyond','hiirogekka:future','gimmedablood:future','kissinglucifer:future','felis:future','gengaozo:future','temptation:future','worldender:beyond') if cid not in features],baseline=dict(communityMAE=ref['communityMAE'],officialOnlyMAE=ref['officialOnlyMAE']),cv=results,selectedDedash=dname,screeningBest=min(results,key=lambda v:v['communityMAE'])['name'],constructAudit=audit,dedashAgreement=agreement,limitations=['Projected path proxies are not exact visibility or occlusion; arc_hidden is a near-path/note-head proxy, not measured rendered hidden fraction.','Direction changes sampled four subdivisions per arc; high-frequency unrepresented geometry may be missed.','True traces recovered independently from AFF; noinput traces assumed visible unless hidegroup. Camera/scenecontrol hiding is not simulated.','Positive construct magnitudes and unit conversions unvalidated by human labels.','Repeated folds and many grids: selected confidence intervals are exploratory, not independent or multiple-comparison corrected.','Red and Blue BYD is the same chart as Red and Blue and Green BYD; audit reports Red and Blue FTR plus that single BYD.'],recommendation='Pass the complete CI-supported screened profile to production-comparable CV; individual reading proxies have no demonstrated predictive improvement. Do not deploy from ridge screening. Port validated onset suppression and color-side removal to C++ only after production CV and visual construct validation; keep per-subfeature ledgers and zero/invariance checks.',cppPort='Reuse native Source connections; add same-colour end/start continuation classification, emit filtered onset facts; remove colorSideRows from reading composition; emit sampled visible-path interaction/turn ledgers with camera/depth semantics before adopting occlusion proxies.')
 atomic_json(REPORT,report);atomic_json(OUT/'features.json',artifactfile);print('Complete',flush=True)

def main():
 p=argparse.ArgumentParser();p.add_argument('--limit',type=int,default=0);p.add_argument('--evaluate',action='store_true');p.add_argument('--shard',type=int,default=0);p.add_argument('--shards',type=int,default=1);p.add_argument('--refresh-only',action='store_true');p.add_argument('--refresh-until',type=int,default=0);p.add_argument('--evaluation-only',action='store_true');args=p.parse_args()
 if args.refresh_only:refresh_readability(args.shard,args.shards,args.refresh_until);return
 if not args.evaluation_only:extract(args.limit,args.shard,args.shards)
 if args.evaluate:evaluation()
if __name__=='__main__':main()
