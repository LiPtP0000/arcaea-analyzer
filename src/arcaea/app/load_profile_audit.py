"""Print/export whole-corpus dual profile acceptance without refitting anything."""
from collections import Counter
from pathlib import Path
import json
from arcaea.app.independent_frontend import selected_snapshot
from arcaea.app.load_profile import AXES

def main():
    s=selected_snapshot(index_aff=False)
    profiles={}
    max_error=0.
    for cid in sorted(s.rows):
        p=s.point(cid)
        profiles[cid]=p['loadProfile']
        original=s.predict_features(s.model,p['features'])
        assert original['estimate']==p['estimate']
        assert original['axisContributions']==p['axisContributions']
        max_error=max(max_error,abs(p['intercept']+sum(p['axisContributions'].values())-p['estimate']))
        for a,v in p['loadProfile'].items():
            assert v['raw_feature_value'] is not None and 0<=v['raw_feature_score']<=10
            assert v['raw_feature_total']==len(s.rows)
            assert not v['is_near_zero'] or (v['contrib_grade']=='—' and v['contrib_score'] is None)
    assert len(profiles)==728
    for title,key,grades in [('模型贡献分位','contrib_grade',['S','A','B','C','D','F','—']),('物理特征分位','raw_feature_grade',['S','A','B','C','D','F'])]:
        print('\n'+title+'：张数（占全728比例）')
        print('维度\t'+'\t'.join(grades))
        for a in AXES:
            counts=Counter(p[a][key] for p in profiles.values())
            assert sum(counts.values())==728
            print(a+'\t'+'\t'.join(f'{counts[g]} ({counts[g]/728:.4%})' for g in grades))
    print('\n典型案例：contrib_value / grade | raw_value / score / grade / rank')
    for cid in ('tempestissimo:beyond','testify:beyond','designant:future','designant:beyond'):
        print(cid)
        for a,v in profiles[cid].items():
            print(f"  {a}: {v['contrib_value']:.12g} / {v['contrib_grade']} | {v['raw_feature_value']:.12g} / {v['raw_feature_score']:.1f} / {v['raw_feature_grade']} / {v['raw_feature_rank']}/{v['raw_feature_total']}")
    print(f'\n模型预测及逐项贡献保持完全一致；最大对账误差 {max_error:.3g}')
    out=Path('runs/p12-dual-profile');out.mkdir(exist_ok=True,parents=True)
    (out/'profiles-728.json').write_text(json.dumps(profiles,ensure_ascii=False,indent=2)+'\n')

if __name__=='__main__':main()
