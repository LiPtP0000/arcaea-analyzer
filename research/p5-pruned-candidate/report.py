"""Paired family bootstrap and complete OOF review artifacts."""
from pruned import *
from scipy.stats import rankdata,spearmanr
import csv
METRICS=['communityMAE','communityRMSE','communitySpearman','highBias','officialMAE']
def csvwrite(name,rows):
    with (OUT/name).open('w') as stream:
        w=csv.DictWriter(stream,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def table(headers,rows):return ['| '+' | '.join(headers)+' |','|'+'|'.join(['---']*len(headers))+'|']+['| '+' | '.join(map(str,row))+' |' for row in rows]
def support(b):
    q=b['foldSupport'];span=np.mean([x['span'] for x in q],0);var=np.mean([x['variance'] for x in q],0)
    return {g:dict(mean=float(np.mean([x['mean'][j] for x in q])),span=float(span[j]),spanShare=float(span[j]/span.sum()),radarSpanShare=float(span[j]/span[2:].sum()) if j>=2 else None,varianceShare=float(var[j]/var.sum()),effectiveZeroFolds=None if g=='bonus' else int(sum(x['zeroSpan'][j] for x in q)),constantFolds=int(sum(x['effectiveZero'][j] for x in q))) for j,g in enumerate(r.GROUPS)}
def boot(rows,bundles):
    names=list(bundles);pred=np.array([b['pred'] for b in bundles.values()]);y=np.array([q['community'] if q['community'] is not None else q['official'] for q in rows]);c=np.array([q['community'] is not None for q in rows]);groups=np.array([q['group'] for q in rows]);result={};comp={}
    for metric,mask in [('communityMAE',c),('communityRMSE',c),('communitySpearman',c),('highBias',c&(y>=11)),('officialMAE',~c)]:
        ix=np.flatnonzero(mask);blocks=[ix[groups[ix]==g] for g in sorted(set(groups[ix]))];rng=np.random.default_rng(931)
        def stat(ii):
            e=pred[:,ii]-y[ii]
            if metric.endswith('MAE'):return abs(e).mean(1)
            if metric.endswith('RMSE'):return np.sqrt((e*e).mean(1))
            if metric=='highBias':return e.mean(1)
            ranks=rankdata(np.vstack([pred[:,ii],y[ii]]),axis=1);return np.corrcoef(ranks)[:-1,-1]
        point=stat(ix);draw=np.array([stat(np.concatenate([blocks[i] for i in rng.integers(len(blocks),size=len(blocks))])) for _ in range(3000)])
        ci=np.nanquantile(draw,[.025,.975],axis=0);result[metric]={n:dict(value=float(point[j]),ci95=ci[:,j].tolist()) for j,n in enumerate(names)}
        for a in names:
            for b in names:
                if a==b:continue
                i=names.index(a);j=names.index(b);comp.setdefault(a+' vs '+b,{})[metric]=dict(delta=float(point[i]-point[j]),ci95=np.nanquantile(draw[:,i]-draw[:,j],[.025,.975]).tolist())
    return result,comp

def main():
    rows,parent=p4.setup();ids=[q['id'] for q in rows];features=s.read(OUT/'features.json');selection=s.read(OUT/'selection.json');VARIANTS.update(s.read(OUT/'variants.json'));configure()
    refs={'P2':s.read(OUT/'P2.json')};refs.update({'P4 '+n:s.read(p4.OUT/(n+'.json')) for n in ['base-burst-only','arc-upper-penalty','combined-unregularized']})
    refs['clean-base']=s.read(OUT/'clean-base.json')
    bundles=dict(refs,**{n:s.read(OUT/(n+'.json')) for n in VARIANTS},**{'pruned-best':s.read(OUT/'pruned-best.json'),'final-candidate':s.read(OUT/'final-candidate.json')})
    metrics,comparisons=boot(rows,bundles);ss={n:support(b) for n,b in bundles.items()};final=bundles['final-candidate'];base=bundles['P2'];a=np.array(final['contributions']);community=np.array([q['community'] is not None for q in rows]);y=np.array([q['community'] if q['community'] is not None else q['official'] for q in rows]);pred=np.array(final['pred']);old=np.array(base['pred']);res=pred-y
    diffs=dict(past='PST',present='PRS',future='FTR',beyond='BYD',eternal='ETR',inscribed='INS')
    def title(q):return q['title']+' '+diffs[q['id'].split(':')[1]]
    records=[]
    for i,q in enumerate(rows):
        neighbors=community&(abs(y-y[i])<=.25);neighbors[i]=False
        delta=a[i,2:]-np.median(a[neighbors,2:],axis=0) if neighbors.any() else np.full(8,np.nan)
        order=np.argsort(-abs(delta))[:2]
        axes='；'.join(r.LABELS[r.RADAR[j]]+f'{delta[j]:+.3f}' for j in order) if neighbors.any() else '无邻域'
        records.append(dict(id=q['id'],chart=title(q),group=q['group'],label=float(y[i]),P2Prediction=float(old[i]),P2Residual=float(old[i]-y[i]),finalPrediction=float(pred[i]),finalResidual=float(res[i]),residualChange=float(pred[i]-old[i]),prominentAxes=axes,neighborCount=int(neighbors.sum()),**{g:float(a[i,j]) for j,g in enumerate(r.GROUPS)}))
    cc=[records[i] for i in np.flatnonzero(community)];oo=[records[i] for i in np.flatnonzero(~community)];assert len(cc)==156 and len(oo)==454
    csvwrite('community-predictions.csv',cc);csvwrite('official-predictions.csv',oo)
    positive=sorted(cc,key=lambda q:-q['finalResidual'])[:20];negative=sorted(cc,key=lambda q:q['finalResidual'])[:20]
    csvwrite('positive-top20.csv',positive);csvwrite('negative-top20.csv',negative)
    ablation=[dict(variant=n,**{m:metrics[m][n]['value'] for m in METRICS},densityShare=ss[n]['density']['spanShare'],radarZeroFolds=sum(ss[n][g]['effectiveZeroFolds'] for g in r.RADAR),bonusConstantFolds=ss[n]['bonus']['constantFolds']) for n in bundles];csvwrite('ablation.csv',ablation)
    csvwrite('axis-support.csv',[dict(variant=n,axis=g,**v) for n,groups in ss.items() for g,v in groups.items()])
    activation=np.zeros(len(rows),bool)
    for path in (OUT/'cv'/selection['final']).glob('*.json'):
        rec=s.read(path);train=np.array([cid in rec['trainIds'] for cid in ids]);ff,_,_=inputs(features,ids,train,selection['final'])
        for cid in rec['testIds']:activation[ids.index(cid)]|=ff[ids.index(cid)]['bonus_instant']>1e-10
    def stats(mask):
        v=a[mask,1];return dict(count=int(mask.sum()),mean=float(v.mean()) if len(v) else 0.,p90=float(np.quantile(v,.9)) if len(v) else 0.,maximum=float(v.max()) if len(v) else 0.)
    bonus=dict(triggered=stats(activation),awarded=stats(a[:,1]>1e-7),constantFolds=ss['final-candidate']['bonus']['constantFolds'],top10=[records[i] for i in np.argsort(-a[:,1])[:10]])
    targets=[q for q in records if q['id'] in r.TARGETS or q['id'].startswith('gengaozo:')];csvwrite('targets.csv',targets)
    arcTargets=[dict(variant=n,id=q['id'],prediction=b['pred'][i],residual=b['pred'][i]-y[i]) for n,b in bundles.items() for i,q in enumerate(rows) if q['id'] in ['tasogare:eternal','aethercrest:future','worldender:beyond','breachoffaith:beyond']];csvwrite('arc-targets.csv',arcTargets)
    correlations={k:{ref:float(spearmanr([features[cid][k] for cid in ids],[features[cid][ref] for cid in ids]).statistic) for ref in ['input_rate','aim_pure']} for k in ['coord_role_split_intensity','coord_async_switch']+p4.RHYTHM};csvwrite('correlations.csv',[dict(feature=k,**v) for k,v in correlations.items()])
    result=dict(selection=selection,metrics=metrics,comparisons=comparisons,support=ss,bonus=bonus,correlations=correlations,targets=targets,positiveTop20=positive,negativeTop20=negative,replaceP2=False)
    if (OUT/'verification.json').exists():result['verification']=s.read(OUT/'verification.json')
    s.write(OUT/'results.json',result)
    lines=['# P5 剪枝候选评审','','本轮完成候选定型，建议保留为待人工评审候选，暂不正式替换 P2。线上选择与前端未改动。', '',f'选型：协调 `{selection["coord"]}`；节奏 `{selection["rhythm"]}`；Arc `{selection["arc"]}`；最终 `{selection["final"]}`。', '',
    '610张冻结开发谱（社区156、仅官方454；社区≥11仅18张），3 seeds × 8 folds，完整沿用P2歌曲/版本家族分组。尺度positive q90、节点q75、instant门槛q95只在训练折拟合。3000次配对歌曲组bootstrap（seed 931）。下表及极值均为三seed OOF均值，未用全样本训练预测冒充OOF。分组内CV训练无泄漏；开发集反复选型有选择偏差，未执行嵌套选型或独立确认，区间未校正多重比较。官方7.x训练用区间损失，报告用点标签。', '',
    '剪枝固定：新技巧、仅爆发sqrt、纯轨迹Arc、单instant Bonus、原视觉尺度（与P4 burst-only相同视觉特征集合）。dynamic、kinematic及旧role_split不进入任何P5模型。clean-base定义为coord-old（旧协调+entropy节奏+arc-fix）；pruned-best为最优特征组合的λ0。未补曲名分、未修改标签。协调先在entropy背景对决，节奏随后在胜出协调背景对决；非全因子搜索，不声称排除所有交互。', '',
    '强度定义：'+intensity.DEFINITION+' 参数固定于机制设计，未按标签调节；尺度与样条系数仍逐训练折拟合。静态Hold保留持续角色，移动Arc额外增加耦合压力。', '',
    '选型规则见protocol.json：四主指标等权排名，MAE破同分；强度须对两个控制均非劣（误差容差0.0005、Spearman容差0.002）、至少2/3 seed MAE非劣，且两项相关不负；节奏在容差内优先entropy；正则不得超出相对λ0的同一容差。不用跨度保留损害精度的项。','','## 完整对照', '']
    lines+=table(['方案','社区MAE','RMSE','Spearman','≥11 Bias','官方MAE','密度跨度','八轴零折','Bonus常数折'],[[q['variant']]+[f'{q[m]:.6f}' for m in METRICS]+[f'{q["densityShare"]:.2%}',q['radarZeroFolds'],q['bonusConstantFolds']] for q in ablation])
    lines+=['','## final-candidate 相对 P2 配对差值','']+table(['指标','差值','95%区间'],[[m,f'{v["delta"]:+.6f}',f'[{v["ci95"][0]:+.6f}, {v["ci95"][1]:+.6f}]'] for m,v in comparisons['final-candidate vs P2'].items()])
    lines+=['','## 十项支撑','']+table(['项目','平均贡献','平均跨度','十项跨度份额','雷达内部份额','边际方差份额','有效零折','常数折'],[[r.LABELS[g],f'{v["mean"]:.6f}',f'{v["span"]:.6f}',f'{v["spanShare"]:.2%}',f'{v["radarSpanShare"]:.2%}' if v['radarSpanShare'] is not None else '不适用',f'{v["varianceShare"]:.2%}',str(v['effectiveZeroFolds'])+'/24' if v['effectiveZeroFolds'] is not None else '不适用',str(v['constantFolds'])+'/24'] for g,v in ss['final-candidate'].items()])
    lines+=['','跨度为24训练折合组贡献P95−P5均值；有效零折以跨度<1e−7定义，常数折以全范围<1e−7定义。Bonus零折不适用。雷达内部仅归一化八轴跨度；边际方差份额不分摊协方差，零边际占比保持未定义。','','## instant Bonus','',f'原始OOF门槛触发：{bonus["triggered"]}；实际获分（>1e−7）：{bonus["awarded"]}；常数折 {bonus["constantFolds"]}/24。门槛触发取三seed任一测试折触发，统计加分为三seed均值。','']+table(['Top','谱面','instant加分'],[[j+1,q['chart'],f'{q["bonus"]:.6f}'] for j,q in enumerate(bonus['top10'])])
    lines+=['','## 强度相关性','']+table(['子项','输入率Spearman','纯定位Spearman'],[[k,f'{v["input_rate"]:.6f}',f'{v["aim_pure"]:.6f}'] for k,v in correlations.items()])
    lines+=['','## 标志谱核查','']+table(['谱面','P2残差','候选残差','变化'],[[q['chart'],f'{q["P2Residual"]:+.6f}',f'{q["finalResidual"]:+.6f}',f'{q["residualChange"]:+.6f}'] for q in targets])
    lines+=['','## Arc重点对照','']+table(['谱面','arc-fix残差','arc-upper-penalty残差'],[[title(q)]+[f"{bundles[n]['pred'][i]-y[i]:+.6f}" for n in ['arc-fix','arc-upper-penalty']] for i,q in enumerate(rows) if q['id'] in ['tasogare:eternal','aethercrest:future','worldender:beyond','breachoffaith:beyond']])
    lines+=['','强度修复了相关方向，但相比async-only，RMSE增加0.003926、官方MAE增加0.001084，超过预设非劣容差，因此淘汰。entropy相对旧节奏改善社区MAE/RMSE及官方MAE；加入jump或full未带来稳健综合收益，因此保留单entropy。Arc上段惩罚改善社区三指标，官方MAE微增0.000084；选中温和上段惩罚。xlight/light未赢得综合排名，最终λ0。', '',
    '候选相对P2：RMSE与仅官方MAE配对区间完全小于0；社区MAE、Spearman与高段Bias区间跨0，不能称五项全部显著改善。密度跨度份额30.11%，较P2仅小幅下降；八轴零折与Bonus常数折均0/24，但不等于各轴均有独立有效性证据。', '',
    'Astral Quantization撤回视觉sqrt后仍由+0.024411恶化到+0.261619，没有恢复正常，不能将P4单项消融解读为拼接后的保证。Designant、Twilight、Aether、Viyella、Magnolia及Testify改善；World Ender、NULL、G e n g a o z o退步；Breach略有改善但仍低估约0.489；Red and Blue and Green仍低估约1.208。这些均进入替换评审，不按曲名修正。']
    lines+=['','Arc重点四谱所有对照预测/残差见arc-targets.csv。各对决两两五指标配对区间完整保存在results.json（包括被淘汰方案），不把区间跨0的细小改善说成稳定收益。','','## 最终结论与极端误差','',
    '剪枝带来的总体变化以配对区间为准，不能把开发扫描中的最优结果当成独立证据。候选可进入人工审阅，但尚不建议正式替换P2：需结合下列极值、标志谱退步和人工尺度锚点评审；软件单调性/对账只确认实现，不证明物理有效。纯轨迹Arc没有编码颜色防串蛇碰撞及特殊视觉机制；极端机制谱仍可能严重低估，不能靠总体均值覆盖。', '',
    '偏差轴：候选OOF八轴加分相对同社区定数±0.25邻域中位数的差（排除自身），列绝对差最大的两轴，单位为预测定数加分。它们描述相对结构，包含重拟合与相关轴联动，不是残差的因果归因。邻域样本数及全部十项贡献见逐谱CSV。残差变化=候选残差−P2残差；正数表示预测上移，是否改善须看绝对残差。']
    for heading,items in [('表 A：最大正残差 Top 20',positive),('表 B：最大负残差 Top 20',negative)]:
        lines+=['','### '+heading,'']+table(['排名','谱面','社区定数','P2 残差','最终候选预测','最终候选残差','残差变化（相对 P2）','最突出的1–2项偏差轴'],[[j+1,q['chart'],f'{q["label"]:.3f}',f'{q["P2Residual"]:+.3f}',f'{q["finalPrediction"]:.3f}',f'{q["finalResidual"]:+.3f}',f'{q["residualChange"]:+.3f}',q['prominentAxes']] for j,q in enumerate(items)])
    lines+=['','验证与运行日志见verification.json。复现：pruned.py → report.py → test_physical.py；通过src/arcaea/app/python.sh串行运行。精确折模型保留于cv/；final-candidate.json为OOF评价包，不是已发布模型。']
    if result.get('verification',{}).get('passed'):
        lines+=['','验证全部通过：npm test、npm run test:research、npm run check:formulas；12项机制/隔离审计覆盖全部288个P5折模型，逐折重建尺度、节点、训练门槛，核对家族分组、非负单调性、OOF贡献还原及独立AFF坐标。首次npm test的9处socket权限错误已保存在npm-test-sandbox.log；经授权在沙箱外串行完整重跑，最终退出码见verification.json。']
    (OUT/'REPORT.md').write_text('\n'.join(lines)+'\n')
if __name__=='__main__':main()
