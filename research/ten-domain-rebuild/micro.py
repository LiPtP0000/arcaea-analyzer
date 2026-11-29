"""Microscopic exported-plan diagnostics; no re-solve or human-optimal claim."""
import sys
from rebuild import *
sys.path.insert(0,str(p2.OUT))
import micro as old_micro
# When run as __main__, import resolves the previous study's micro module.

def main():
    rows,_=setup();lookup={r['id']:r for r in rows};result={};csvrows=[]
    for cid in TARGETS:
        assert cid in lookup,cid
        plan,source=s.plan_source(cid);kinds={o['id']:o['kind'] for o in source['objects']}
        with np.load(p2.OUT/'frames'/(cid.replace(':','--')+'.npz')) as z:old={k:z[k] for k in z.files}
        m=geo.measure(plan,kinds,old,f)
        if cid in ('testify:beyond','aethercrest:future'):score=m['curves']['bonus_event']+m['curves']['bonus_dynamic']
        elif cid=='tasogare:eternal':score=m['curves']['arc_complex']
        else:score=m['curves']['tech_side']+m['curves']['tech_crowd']
        scores=np.convolve(score,np.ones(16),mode='valid');chosen=[]
        for k in np.argsort(-scores,kind='stable'):
            if all(abs(int(k)-q)>=16 for q in chosen):chosen.append(int(k))
            if len(chosen)==3:break
        periods=[]
        for k in chosen:
            start=m['audit']['originMs']/1000+(m['ends'][k]/1e6-m['seconds'][k]);end=start+sum(m['seconds'][k:k+16])
            q=old_micro.summary(plan,kinds,start,end)
            q['geometryMeans']={key:float(np.mean(value[k:k+16])) for key,value in m['curves'].items()}
            q['arcRawMean']=float(old['x'][k:k+16,p2.KEYS.index('arc_control')].mean())
            q['contactPathJumps']=[dict(contact=c['id'],maximumSegmentSpeed=float(max(
                [np.linalg.norm(np.array(b['point'])-a['point'])/max(1e-9,(b['timeMs']-a['timeMs'])/1000)
                 for a,b in zip(c['path'],c['path'][1:])]+[0.]))) for c in plan['contacts']
                if c['startMs']/1000<end and c['endMs']/1000>start]
            q['contactPathJumps']=sorted(q['contactPathJumps'],key=lambda x:-x['maximumSegmentSpeed'])[:3]
            periods.append(q)
            for finger,v in q['fingers'].items():
                csvrows.append([cid,start,end,finger,v['pathDistance'],v['transferDistance'],v['downs'],v['ups'],q['peakFingers'],q['multiSeconds'],q['sameHandRelativeDistance'],q['geometryMeans']['tech_side'],q['geometryMeans']['tech_crowd']])
        extra=[]
        if cid=='tasogare:eternal':
            extra.append(old_micro.summary(plan,kinds,54,58))
            # P2's 250ms grid is anchored at the first actual contact (77ms
            # here). Preserve both exact54s and the shorthand '54-58s' grid
            # window so a boundary down is not silently lost in comparisons.
            offset=(m['audit']['originMs']%250)/1000
            extra.append(dict(windowConvention='P2 first-contact anchored grid',
                              **old_micro.summary(plan,kinds,54+offset,58+offset)))
        result[cid]=dict(title=lookup[cid]['title'],features=m['features'],audit=m['audit'],periods=periods,extraWindows=extra,
                        solverCaveat='Coverage-valid fixed B path, no optimality proof. High segment speeds may reflect piecewise interpolation, not actual hand motion. Anatomical backhand and exact collision/anti-snake clearance unavailable.')
        print('micro',cid,flush=True)
    s.write(OUT/'micro.json',result)
    with (OUT/'micro-fingers.csv').open('w') as stream:
        w=csv.writer(stream);w.writerow(['id','start','end','finger','pathDistance','transferDistance','downs','ups','peakFingers','multiSeconds','relativeDistance','sideCross','crowd']);w.writerows(csvrows)
if __name__=='__main__':main()
