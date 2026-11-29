"""User-requested ordinary/anomaly split for Lament Rain, without label changes."""
from common import *
import shutil,copy,re
from arcaea.app.pipeline import native
from arcaea.app.prepare_designant import project_execution
from arcaea.demands.independent import quality
from arcaea.common.chart_scope import included
sys.path.insert(0,str(ROOT/'runs/p8e-release'))
from physical_extract import extract

def archive():
    dest=OUT/'designant-only';assert not dest.exists();dest.mkdir()
    for name in ('evaluation','raw'):shutil.move(str(OUT/name),str(dest/name))
    shutil.copytree(OUT/'phase0_baseline',dest/'phase0_baseline')
    (dest/'phase1_solver_b').mkdir();shutil.copy2(OUT/'phase1_solver_b/inputs-label-free.json',dest/'phase1_solver_b/inputs-label-free.json')
    for name in ('preview-inputs.json','baseline-bootstrap.json','paired-family-bootstrap-3000.json','decision.json','FINAL_FROZEN.json','PHYSICS_FROZEN.json','state.json','PREREGISTERED.json','delivery-audit.json','final-test.json','full-predictions.json','final-refit-audit.json','phase1-B1f-q18.json','phase1-B1f-q16.json','phase1-constructs.json','construct-raw.json','construct-audit.json','selection.log'):
        if (OUT/name).exists():shutil.copy2(OUT/name,dest/name)
    for curve in ('B1f-q18','B1f-q16'):
        for difficulty in ('future','beyond'):
            src=OUT/f'phase1_solver_b/candidates/{curve}/lamentrain--{difficulty}.json.gz';target=dest/f'candidates/{curve}/{src.name}';target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(src,target)
    # The original historical control is unchanged; reuse its exact 24 folds.
    shutil.copytree(dest/'evaluation/Original-P8D',OUT/'evaluation/Original-P8D')
    write(OUT/'raw/Original-P8D.json.gz',read(dest/'raw/Original-P8D.json.gz'))

def main():
    guard();archive();manifest=read(OUT/'phase1_solver_b/inputs-label-free.json');by_id={r['id']:r for r in manifest['rows']};previews=read(OUT/'preview-inputs.json');audit={}
    previews['charts']=[c for c in previews['charts'] if included(c['id'])]
    catalog=read(Path(__import__('arcaea.app.pipeline',fromlist=['configuration']).configuration()['catalog']))
    for difficulty in ('future','beyond'):
        cid='lamentrain:'+difficulty;original=Path(by_id[cid]['folder']);oldplan=read(original/'execution.json.gz');oldsource=read(original/'source.json.gz');modes={};audit[cid]={}
        entry=next(r for r in catalog if r['song_id']=='lamentrain' and r['difficulty']==difficulty)
        for mode in ('normal','anomaly'):
            folder=OUT/'effects-inputs'/cid.replace(':','--')/mode;folder.mkdir(parents=True,exist_ok=True)
            text=re.sub(r'^DesignantMode:.*\n','',(original/'chart.aff').read_text(),flags=re.M);aff=folder/'chart.aff';aff.write_text('DesignantMode:'+mode+'\n'+text)
            source=native('judgment',aff,work=OUT/'workers')
            if mode=='normal':plan=project_execution(oldplan,oldsource,source,aff,OUT/'workers')
            else:plan=native('check',aff,plan=oldplan,work=OUT/'workers')
            q=quality({},plan)
            if not q['usable']:plan=native('repair',aff,plan=plan,work=OUT/'workers');q=quality({},plan)
            assert q['usable'],(cid,mode);plan=native('check',aff,plan=plan,work=OUT/'workers');q=quality({},plan);assert q['usable'];q.update(missingPlan=False,physicalClean=True,legalityStatus=plan['report']['status'])
            facts=native('aff-reading',aff,work=OUT/'workers');measured=extract(plan,source,facts)
            for file,value in [('source.json.gz',source),('execution.json.gz',plan),('aff-reading.json.gz',facts)]:write(folder/file,value)
            end=max(c['endMs'] for c in plan['contacts']);origin=plan.get('timeOriginMs',0);evidence=[]
            for a in range(0,int(end)+1,2000):
                b=min(a+2000,end)
                if b>a:evidence.append(dict(startMs=a+origin,endMs=b+origin,sources=[o['id'] for o in source['objects'] if o['timeMs']<b and o['endMs']>=a],contributions={},totalContribution=None,contributionStatus='unallocated'))
            write(folder/'evidence.json.gz',dict(evidence=evidence))
            row=dict(input=str(folder.resolve()),raw=measured['p8d'],quality=q,sourceJudgments=len(source['judgments']),scoreCount=source['scoreCount'],audit=measured['audit']);write(folder/'measured.json',row);modes[mode]=row
            audit[cid][mode]=dict(judgments=len(source['judgments']),scoreCount=source['scoreCount'],replayPassed=True)
            print('REFRESH',cid,mode,len(source['judgments']),flush=True)
        assert modes['normal']['scoreCount']==modes['anomaly']['scoreCount']
        previews['charts'].append(dict(id=cid,catalog=dict(id=cid,key=cid,title=entry['song_name'],artist='',difficulty=difficulty,level=str(entry['constant']),official=entry['constant']),originalAff=str((original/'chart.aff').resolve()),previews=modes))
        by_id[cid]['folder']=modes['normal']['input']
    raw=read(OUT/'phase0_baseline/b0-raw.json.gz');by_chart={c['id']:c for c in previews['charts']}
    for cid in audit:raw[cid]=by_chart[cid]['previews']['normal']['raw']
    write(OUT/'preview-inputs.json',previews);write(OUT/'lamentrain-audit.json',audit);write(OUT/'phase1_solver_b/inputs-label-free.json',manifest)
    write(OUT/'phase0_baseline/b0-raw.json.gz',raw)
    for name in ('Base-P10','Ref-P8D-clean'):write(OUT/f'raw/{name}.json.gz',raw)
    for name in ('dataset-728.json','phase0_baseline/rows.json'):
        rows=read(OUT/name)
        for r in rows:
            if r['id'] in by_chart:r.update(quality=by_chart[r['id']]['previews']['normal']['quality'],inputMode='normal')
        write(OUT/name,rows)
    p=read(OUT/'PREREGISTERED.json');p['inputExpansion']=dict(request='User explicitly requested the same split for Lament Rain Future and Beyond',charts=list(audit),parametersChanged=False,candidatesUnchanged=True,selectionRestarts=True,training=610,test=118);write(OUT/'PREREGISTERED.json',p)
    write(OUT/'DATA_REVISION.json',dict(scope='Designant and Lament Rain Future/Beyond',changedIds=list(audit),previewPairs=4,ordinaryTrainingOnly=True))
    cfg=read(ROOT/'config/frontend-a.json');cfg['optionalInputCharts']=list(by_chart);from arcaea.common.runtime import atomic_json;atomic_json(ROOT/'config/frontend-a.json',cfg)
if __name__=='__main__':main()
