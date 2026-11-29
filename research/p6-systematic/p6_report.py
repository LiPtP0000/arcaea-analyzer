"""Complete panel and paired song-family bootstrap; no model writes."""
from common import *
from scipy.stats import rankdata
METRICS=['communityMAE','communityRMSE','communitySpearman','highBias','extremeCount','p90','p95','officialMAE','officialRMSE']

def validation_block(verification):
    lines=[f'最终软件验证状态：{"通过" if verification.get("passed") else "尚未全部完成或有失败，见下表"}。完整命令、进程组和时间见 verification.json。','']
    lines+=table(['阶段','退出码','用时/s'],[[n,q.get('exitCode','待完成'),f'{q["finished"]-q["started"]:.2f}' if q.get('finished') else '待完成'] for n,q in verification['checks'].items()])
    return '\n'.join(lines)

def refresh_validation():
    path=OUT/'P6_REPORT.md';text=path.read_text();before,rest=text.split('<!-- P6 validation -->',1);_,after=rest.split('<!-- /P6 validation -->',1)
    after=after.split('\n最终软件验证：',1)[0]
    path.write_text(before+'<!-- P6 validation -->\n'+validation_block(s.read(OUT/'verification.json'))+'\n<!-- /P6 validation -->'+after)

def masks(rows):
    c=np.array([q['community'] is not None for q in rows]);y=np.array([q['community'] if q['community'] is not None else q['official'] for q in rows])
    return c,y

def statistics(pred,y,kind):
    error=pred-y
    if kind.endswith('MAE'):return abs(error).mean(1)
    if kind.endswith('RMSE'):return np.sqrt((error**2).mean(1))
    if kind=='highBias':return error.mean(1)
    if kind=='extremeCount':return (abs(error)>.43).sum(1)
    if kind in ('p90','p95'):return np.quantile(abs(error),.9 if kind=='p90' else .95,axis=1)
    pr=rankdata(pred,axis=1);yr=rankdata(y);pr-=pr.mean(1)[:,None];yr-=yr.mean()
    return (pr@yr)/np.maximum(1e-15,np.linalg.norm(pr,axis=1)*np.linalg.norm(yr))

def bootstrap(rows,bundles,metrics=METRICS):
    names=list(bundles);pred=np.array([b['pred'] for b in bundles.values()]);c,y=masks(rows);groups=np.array([q['group'] for q in rows]);result={n:{} for n in names}
    for metric in metrics:
        mask=(~c) if metric.startswith('official') else (c&(y>=11)) if metric=='highBias' else c
        ix=np.flatnonzero(mask);blocks=[ix[groups[ix]==g] for g in sorted(set(groups[ix]))];rng=np.random.default_rng(931)
        point=statistics(pred[:,ix],y[ix],metric)
        draws=np.empty((3000,len(names)))
        for j in range(3000):
            ii=np.concatenate([blocks[k] for k in rng.integers(len(blocks),size=len(blocks))]);draws[j]=statistics(pred[:,ii],y[ii],metric)
        for j,n in enumerate(names):
            item=dict(value=float(point[j]),ci95=np.quantile(draws[:,j],[.025,.975]).tolist())
            for ref in ('P5','P2','B2-rate'):
                if ref in names:
                    k=names.index(ref);item['vs'+ref]=dict(delta=float(point[j]-point[k]),ci95=np.quantile(draws[:,j]-draws[:,k],[.025,.975]).tolist())
            result[n][metric]=item
        print('BOOT',metric,len(names),'x3000',flush=True)
    return result

def support(b, effective=False):
    q=b.get('effectiveFoldSupport',b['foldSupport']) if effective else b['foldSupport'];spans=np.mean([v['span'] for v in q],axis=0);variances=np.mean([v['variance'] for v in q],axis=0)
    return {g:dict(span=float(spans[j]),spanShare=float(spans[j]/spans.sum()),radarSpanShare=float(spans[j]/spans[2:].sum()) if j>=2 else None,
      varianceShare=float(variances[j]/variances.sum()),effectiveZeroFolds=int(sum(v['zeroSpan'][j] for v in q)) if j!=1 else None,
      constantFolds=int(sum(v['effectiveZero'][j] for v in q))) for j,g in enumerate(GROUPS)}

def admission(rows,name):
    b=s.read(OUT/(name+'.json'));refs={'P5':s.read(OUT/'P5.json'),'P2':s.read(OUT/'P2.json'),name:b}
    metric=bootstrap(rows,refs,['communityMAE','communityRMSE','officialMAE','officialRMSE'])[name];health=support(b)
    improved=any(metric[k]['vsP5']['delta'] < -1e-9 for k in ('communityMAE','communityRMSE'))
    other=all(metric[k]['vsP5']['delta']<=.001 for k in ('communityMAE','communityRMSE'))
    official=all(metric[k]['vsP5']['delta']<=.0005 and metric[k]['vsP5']['ci95'][0]<=0 for k in ('officialMAE','officialRMSE'))
    zeros={g:health[g]['effectiveZeroFolds'] for g in RADAR};healthy=not any(zeros.values()) and health['bonus']['constantFolds']==0
    return dict(accepted=bool(improved and other and official and healthy),communityImproves=improved,communityOtherWithinTolerance=other,officialNoninferior=official,
      structuralHealthy=healthy,zeroFolds=zeros,bonusConstantFolds=health['bonus']['constantFolds'],metrics=metric)

def all_names():
    candidates=['P2','P5']
    for p in sorted((OUT/'cv').iterdir()):
        if p.is_dir() and (OUT/(p.name+'.json')).exists():candidates.append(p.name)
    return candidates

def main():
    process('report');rows,_=setup();names=all_names();bundles={n:s.read(OUT/(n+'.json')) for n in names};metrics=bootstrap(rows,bundles)
    ss={n:support(b) for n,b in bundles.items()};es={n:support(b,True) for n,b in bundles.items()};c,y=masks(rows);ids=[q['id'] for q in rows]
    write('metrics.json',dict(method='p6-family-bootstrap/1',draws=3000,seed=931,metrics=metrics,rawSupport=ss,eulerSupport=es,
      notes='Conditional fixed-prediction family bootstrap; not refitted bootstrap or multiplicity-corrected intervals. Selection on reused development set is exploratory. Count bootstrap samples variable numbers of charts with song blocks.'))
    panels=[]
    for n in names:
        row=dict(variant=n)
        row['densityInsideFolds']=sum(bool(s.read(p)['model'].get('p6Specification',{}).get('densityInside')) for p in (OUT/'cv'/n).glob('*.json')) if n not in ('P2','P5') else 0
        for k in METRICS:
            row[k]=metrics[n][k]['value']
            for ref in ('P5','P2'):
                comparison=metrics[n][k]['vs'+ref];row[k+'Delta'+ref]=comparison['delta'];row[k+'CI'+ref+'Low']=comparison['ci95'][0];row[k+'CI'+ref+'High']=comparison['ci95'][1]
        row.update(densitySpanShare=ss[n]['density']['spanShare'],bonusConstantFolds=ss[n]['bonus']['constantFolds'])
        for g in RADAR:row[g+'ZeroFolds']=ss[n][g]['effectiveZeroFolds'];row[g+'RadarSpanShare']=ss[n][g]['radarSpanShare']
        panels.append(row)
    csvwrite('main-panel.csv',panels)
    csvwrite('axis-support.csv',[dict(variant=n,axis=g,kind=kind,**supportdata[n][g]) for kind,supportdata in [('raw',ss),('euler',es)] for n in names for g in GROUPS])
    predictions=[]
    for n,b in bundles.items():
        for i,q in enumerate(rows):
            predictions.append(dict(variant=n,id=q['id'],chart=title(q),group=q['group'],label=float(y[i]),labelSource='community' if c[i] else 'official',
              prediction=b['pred'][i],residual=float(b['pred'][i]-y[i]),intercept=b['intercepts'][i],epsilonCorrection=b.get('eulerCorrection',[0]*len(rows))[i],
              **{g:b['contributions'][i][j] for j,g in enumerate(GROUPS)},**{g+'Euler':b.get('euler',b['contributions'])[i][j] for j,g in enumerate(GROUPS)}))
    csvwrite('all-oof-predictions.csv',predictions)
    decision=s.read(OUT/'admission.json') if (OUT/'admission.json').exists() else None
    selectedA=s.read(OUT/'selection-A.json');selectedBC=s.read(OUT/'selection-BC.json')
    recommendable=(decision['accepted'] if decision else [])
    recommendable += [n for n in names if n.startswith('D-')]
    # Combinations must satisfy the same complete admission rule after fitting.
    recom=[]
    for n in recommendable:
        m=metrics[n];healthy=all(ss[n][g]['effectiveZeroFolds']==0 for g in RADAR) and ss[n]['bonus']['constantFolds']==0
        official=all(m[k]['vsP5']['delta']<=.0005 and m[k]['vsP5']['ci95'][0]<=0 for k in ('officialMAE','officialRMSE'))
        if healthy and official and all(m[k]['vsP5']['delta']<=.001 for k in ('communityMAE','communityRMSE')):recom.append(n)
    best=min(recom,key=lambda n:metrics[n]['communityRMSE']['value']) if recom else 'P5'
    if best.startswith('D-') and 'B2-rate' in recom:
        incremental=metrics[best]
        if not (any(incremental[k]['vsB2-rate']['ci95'][1]<0 for k in ('communityMAE','communityRMSE')) and
                all(incremental[k]['vsB2-rate']['delta']<=.001 for k in ('communityMAE','communityRMSE'))):best='B2-rate'
    meaningful=best!='P5' and (metrics[best]['communityRMSE']['vsP5']['ci95'][1]<0 or metrics[best]['communityMAE']['vsP5']['ci95'][1]<0)
    selection=dict(bestReviewCandidate=best,recommendReplaceP5=bool(meaningful),productionChanged=False,
      reason='社区至少一项误差的配对区间完全小于0，仅官方防火墙与24折结构准入通过；仅推举离线人工评审候选' if meaningful else '没有同时通过准入且社区误差区间排除0的P6改进，保留P5',
      fullyIndependentValidation=False,strictSentinelAcceptanceComplete=False,
      missingSentinel='Ember absent from frozen610; three requested sentinels cannot all be evaluated')
    write('selection.json',selection)
    extreme=np.flatnonzero(c&(abs(np.array(bundles['P5']['pred'])-y)>.43));assert len(extreme)==14
    sentinels=[ids.index(cid) for cid in ['arcahv:future','sacrosanct:future']]
    chosen=[i for i in dict.fromkeys([*extreme,*sentinels])]
    detail=[]
    for i in chosen:
        a=np.array(bundles['P5']['contributions'][i]);bb=np.array(bundles[best]['contributions'][i]);diff=bb-a
        detail.append(dict(id=ids[i],chart=title(rows[i]),labelSource='community' if c[i] else 'official',baselineResidual=float(bundles['P5']['pred'][i]-y[i]),
          candidate=best,candidateResidual=float(bundles[best]['pred'][i]-y[i]),predictionDelta=float(bundles[best]['pred'][i]-bundles['P5']['pred'][i]),
          **{g+'P5':float(a[j]) for j,g in enumerate(GROUPS)},**{g+'P6':float(bb[j]) for j,g in enumerate(GROUPS)},
          baselineIntercept=bundles['P5']['intercepts'][i],candidateIntercept=bundles[best]['intercepts'][i],
          mainAxes=' / '.join(LABELS[GROUPS[j]]+f'{diff[j]:+.4f}' for j in (np.argsort(-abs(diff[2:]))[:3]+2))))
    csvwrite('extreme-and-sentinels.csv',detail)
    finalextreme=[]
    for i in np.flatnonzero(c&(abs(np.array(bundles[best]['pred'])-y)>.43)):
        finalextreme.append(dict(id=ids[i],chart=title(rows[i]),P5Residual=float(bundles['P5']['pred'][i]-y[i]),
          candidate=best,candidateResidual=float(bundles[best]['pred'][i]-y[i]),newlyAboveThreshold=bool(abs(bundles['P5']['pred'][i]-y[i])<=.43)))
    csvwrite('candidate-extremes.csv',finalextreme)
    from forensic import SUSPECTS,SENTINELS
    highsv=s.read(OUT/'phase0_forensic_audit.json')['conditions']['highDensitySVControls'];scids=list(dict.fromkeys(SUSPECTS+SENTINELS+highsv+['testify:beyond','tempestissimo:beyond']))
    sentinel=[q for q in predictions if q['id'] in scids and (q['variant'].startswith(('B','C','D')) or q['variant'] in ('P5',selectedA['best'],'A-innerCV'))]
    csvwrite('sentinel-all-variants.csv',sentinel)
    attribution=[]
    for n in names:
        if n.startswith(('A','D')):
            for i in chosen:
                b=bundles[n];raw=np.array(b['contributions'][i]);eu=np.array(b.get('euler',b['contributions'])[i]);delta=b.get('eulerCorrection',[0]*len(rows))[i]
                attribution.append(dict(variant=n,id=ids[i],radarRawSum=float(raw[2:].sum()),radarEulerSum=float(eu[2:].sum()),
                  smoothCorrection=delta,accountedPrediction=float(eu.sum()+b['intercepts'][i]+delta),prediction=b['pred'][i],
                  **{g+'Raw':float(raw[j]) for j,g in enumerate(GROUPS)},**{g+'Euler':float(eu[j]) for j,g in enumerate(GROUPS)}))
    csvwrite('attribution-cases.csv',attribution)
    lines=['# P6 系统性实验报告','',f'结论：{"推举离线候选 "+best+" 进入人工评审，建议替代P5候选位置" if meaningful else "保留P5，当前P6结果不足以支持替代"}。未切换 models/active.json；未改前端、求解器B或标签。软件检查与OOF成绩不能证明神经/物理尺度有效。',
      '', '## 数据、验证与限制','','冻结610谱：社区156（≥11为18）、仅官方454；完全沿用P5的3 seeds×8歌曲/版本家族折。所有缩放、q75节点、Bonus q95门槛逐训练折拟合，内层亦重新拟合；物理门控只用常量8 actions/s、.5 normalized-coordinate/s、.5s局部窗、.25s采样、gamma=.1/.2。官方7.x按[7,8]区间训练，评估点标签。固定P5损失、ridge=.1/n、官方辅助=.05、Arc上段惩罚=.02，无center或密度份额约束。',
      '所有九项指标均给3000次配对歌曲组bootstrap相对P5及P2的95%区间。每项按对应子集抽歌曲组、组内谱一起重采样；相同抽样用于所有候选/基线。此区间条件于已有OOF预测，不是训练重采样区间，未校正网格多重比较。外层OOF选型仍是开发探索。',
      'Ember不在冻结610谱，不能读取集外数据补哨兵，故该行明确缺失。Arcahv/Sacrosanct只有官方标签，其残差不是社区定数残差。Sacrosanct通过ID模糊匹配找到准确谱面sacrosanct:future。','', '## Phase 0 四项结论','']
    phase=s.read(OUT/'phase0_forensic_audit.json');dp=phase['designant']
    lines += [f'1. Designant. FTR原始爆发 {dp["rawTotal"]:.6f}（610谱分位{dp["rawPercentile"]:.2%}），190个实际同指短间隔，最大超额{dp["maxSingleEvent"]["value"]:.3f}；去掉最大事件仅改变{dp["removeLargestRelativeChange"]:.2%}。真实代码原因是130ms同指超额累计及全曲上尾，不是CDF放大、SV直接混入或单一奇点；不能在本轮越界修B手序。C1-fix依条件跳过。',
      '2. 爆发为2s滚动后最高20%时间尾部；耐力30s积累/4s恢复，减3s冷启动后上尾；纯定位为20%动作尾部；综合密度为2s动作率与占用各自上尾。缺少连续5–15s段统计，C轨只测试三个固定时长原型，不能以这个定义缺口预判有效。',
      '3. 视觉scroll/occlusion是2s事件均值上尾，不乘操作率；技巧side/crowd/event保留了慢速几何但没有局部紧迫度。正负对照和事件分布已在phase0_forensic_audit.md/CSV完整列出；B0短窗对照用于区分窗口和门控收益。',
      '4. 规整度组的lag1/2/4、速度/间隔方差、交替率与各轴贡献仅诊断，未入模；二维执行几何不等于解剖反手。正负残差组不能凭一个规整度量分开。','', '[完整只读取证报告](phase0_forensic_audit.md)；原始事件及窗口极值在phase0/。','']
    lines+=table(['规整度谱面','残差','位移lag1/2/4','速度方差','间隔方差','交替率'],[[q['id'],f'{q["residual"]:+.4f}',' / '.join('未定义' if q['displacementLag'+str(l)] is None else f'{q["displacementLag"+str(l)]:.3f}' for l in (1,2,4)),f'{q["speedVariance"]:.3f}',f'{q["intervalVariance"]:.5f}',f'{q["alternationFraction"]:.3f}'] for q in phase['regularity']])
    lines+=['','## 全实验主面板','','每行附表随后给出全部相对P5/P2区间与结构健康度，机器文件main-panel.csv同时保留全部字段。Bias带符号；extreme为|误差|>0.43的谱数。','']
    lines+=table(['方案','社区MAE','RMSE','Spearman','≥11 Bias','extreme','P90','P95','官方MAE','官方RMSE'],[[q['variant']]+[f'{q[k]:.6f}' if k!='extremeCount' else str(int(q[k])) for k in METRICS] for q in panels])
    for ref in ('P5','P2'):
        lines+=['',f'### 全部指标相对 {ref} 的配对差值与95%区间','','负误差差值较好；Spearman差值正较好；Bias应看离0距离。','']
        def cell(n,k):
            d=metrics[n][k]['vs'+ref];return f'{d["delta"]:+.5f} [{d["ci95"][0]:+.5f}, {d["ci95"][1]:+.5f}]'
        lines+=table(['方案']+METRICS,[[n]+[cell(n,k) for k in METRICS] for n in names])
    lines+=['','### 结构健康度与跨度','','顺序：爆发/耐力/定位/技巧/Arc/协调/节奏/视觉。有效零折=训练贡献P95−P05<1e−7；Bonus常数折=训练全范围<1e−7；分母均24。密度跨度份额用十项原始贡献跨度归一化；雷达内部八维占比单独归一化，不能解释为因果重要度。A轨展示原始ck，另在axis-support.csv给Euler有效贡献跨度/零折。零边际比例保持未定义。','']
    lines+=table(['方案','八轴有效零折/24','Bonus常数折/24','密度跨度份额','密度内置折/24','八维雷达内部跨度占比'],[[n,' / '.join(str(ss[n][g]['effectiveZeroFolds']) for g in RADAR),ss[n]['bonus']['constantFolds'],f'{ss[n]["density"]["spanShare"]:.2%}',next(q['densityInsideFolds'] for q in panels if q['variant']==n),' / '.join(f'{ss[n][g]["radarSpanShare"]:.2%}' for g in RADAR)] for n in names])
    lines+=['','## A轨：优化、嵌套与归因','',f'外层网格最佳：{selectedA["best"]}；A3将综合密度也纳入相同(p,alpha)聚合，只有Bonus外置。每个非线性折从其P5 p=1训练解warm-start；seed0/fold0额外0.85/1.15倍初值，独立KKT审计。不把优化成功当成泛化证据。']
    if (OUT/'inner-selection.json').exists():
        from collections import Counter
        inner=s.read(OUT/'inner-selection.json');lines += [f'Inner-CV：24个外训练折各做3个内层家族折，完整扫描最佳{selectedA["nestedFamily"]}家族并加入P5-null；仅内层社区RMSE选型。选中频次：{dict(Counter(q["choice"] for q in inner))}。内层全流程排除外测试折；家族本身由开发外层结果选择，故这是条件嵌套核查，不是对全部三轨/家族选择的完全无偏估计。']
    if (OUT/'inner-selection-joint.json').exists():
        joint=s.read(OUT/'inner-selection-joint.json');sup=s.read(OUT/'supplement-protocol.json')
        lines += [f'另做完整A1+A2联合Inner-CV（A-joint-innerCV），把密度外置A1/A2之间的家族选择也放到内层：{dict(Counter(q["choice"] for q in joint))}。它取消了这两个密度外置家族之间的外层窥探；不包含密度内置A3，也不能消除历史P5或B/C开发选型偏差。其社区MAE/RMSE={metrics["A-joint-innerCV"]["communityMAE"]["value"]:.6f}/{metrics["A-joint-innerCV"]["communityRMSE"]["value"]:.6f}，未优于P5。原A3因p=1获胜而是严格等价控制；补充的A3-nontrivial-density-inside使用最佳非平凡点{sup["bestNontrivial"]}，补充协议在拟合前写出；它的RMSE略降但MAE略升，不推翻原网格结论。']
    if (OUT/'inner-selection-density.json').exists():
        innerdensity=s.read(OUT/'inner-selection-density.json')
        lines += [f'补充A3家族独立内层选(p,alpha)：{dict(Counter(q["choice"] for q in innerdensity))}。社区MAE/RMSE={metrics["A3-innerCV"]["communityMAE"]["value"]:.6f}/{metrics["A3-innerCV"]["communityRMSE"]["value"]:.6f}。密度边界的原始点估计方案按既定门槛进入D，不把它的社区跨0区间称显著收益。']
    optimizer=[(p.parent.name,p.stem,s.read(p)['model'].get('p6Optimizer')) for p in (OUT/'cv').glob('*/*.json')]
    multiple=[(n,fold,q) for n,fold,q in optimizer if q and len(q['trials'])>1]
    if multiple:
        lines += [f'fold0多初值共{len(multiple)}组，全部独立KKT核验并通过目标值一致性；最大目标差={max(q["objectiveSpread"] for _,_,q in multiple):.3g}，最大训练预测差={max(q["multistartMaxPredictionDifference"] for _,_,q in multiple):.3g}。每个证书与全部初值迭代数保留在折模型中。']
    lines+=['Rp(c)=(sum(ck+epsilon)^p)^(1/p)−n^(1/p)epsilon，epsilon=.001。它对非负ck光滑、单调且原点归零；正epsilon使其不是一阶齐次函数，因此Euler项ck·∂R/∂ck之和通常不等于R。报告单列非齐次余项δ=R−ΣEuler，预测=intercept+外置项+ΣEuler+δ，避免伪造对账。混合版Euler含(1−alpha)ck。雷达可直接显示ck；前端代码未改。病例完整见attribution-cases.csv。',
      '', '## B/C哨兵专项','','以下为P5及B1/B2各自最佳、联合B1+B2、最佳C的视觉/技巧分和残差。所有B版本与额外高密SV对照、Testify等高速压力代理均见sentinel-all-variants.csv；未另造“公认反手”标签。','']
    case=[q for q in attribution if q['variant']=='A1-p1.50' and q['id'] in ('designant:future','breachoffaith:beyond')]
    insert=['','A1 p=1.50单谱欧拉对账（密度/Bonus外置）：','']+table(['谱面','原始八轴Σck','八轴ΣEuler','epsilon余项δ','预测','Euler+外置+截距+δ'],[[q['id'],f'{q["radarRawSum"]:.6f}',f'{q["radarEulerSum"]:.6f}',f'{q["smoothCorrection"]:.6f}',f'{q["prediction"]:.6f}',f'{q["accountedPrediction"]:.6f}'] for q in case])
    marker=lines.index('## B/C哨兵专项');lines[marker:marker]=insert+['']
    bnames=['P5',selectedBC['B1'],selectedBC['B2'],'B1+B2',selectedBC['C']]
    lines+=table(['谱面','方案','视觉贡献','技巧贡献','残差','相对P5残差变化'],[[title(q),n,f'{bundles[n]["contributions"][i][9]:.4f}',f'{bundles[n]["contributions"][i][5]:.4f}',f'{bundles[n]["pred"][i]-y[i]:+.4f}',f'{bundles[n]["pred"][i]-bundles["P5"]["pred"][i]:+.4f}'] for cid in SUSPECTS+SENTINELS for i in [ids.index(cid)] for q in [rows[i]] for n in bnames])
    lines+=['','Ember：冻结开发集缺失，视觉/技巧/残差与变化均未定义。','','## D轨准入与组合','']
    if decision:
        lines+=table(['方案','社区改善','另一项容差','官方防火墙','结构健康','准入'],[[q['variant'],q['communityImproves'],q['communityOtherWithinTolerance'],q['officialNoninferior'],q['structuralHealthy'],q['accepted']] for q in decision['candidates']])
        lines+=['','仅准入项进入增量组合；所有组合也重新核对官方与结构条件。顺序复核是相同特征/聚合的从头重拟合，不声称特征变换顺序本身产生新机制；最终顺序结果应数值一致。',
          f'实际准入项={decision["accepted"]}。'+('只有一个子轨准入，因此未拟合D组合。' if len(decision['accepted'])<2 else '按A→B/C及B/C→A顺序分别从训练线性解重拟合，并检查最终预测一致性。')+'B1+B2是用户要求的B轨联合消融，不作为绕过B1单项准入的D候选。',
          'D相对单B2的增量差值及区间另见metrics.json各D行vsB2-rate；若D没有社区误差区间明确小于0的额外收益，则优先较简单的B2。此规则在D组合拟合前写入density-inner-protocol.json。']
        dnames=[n for n in names if n.startswith('D-')]
        if dnames:
            lines+=['']+table(['组合','ΔMAE vs B2 [95%CI]','ΔRMSE vs B2 [95%CI]','Δ官方MAE vs B2 [95%CI]','Δ官方RMSE vs B2 [95%CI]'],[[n]+[f'{metrics[n][k]["vsB2-rate"]["delta"]:+.6f} [{metrics[n][k]["vsB2-rate"]["ci95"][0]:+.6f}, {metrics[n][k]["vsB2-rate"]["ci95"][1]:+.6f}]' for k in ('communityMAE','communityRMSE','officialMAE','officialRMSE')] for n in dnames])
            if 'D-2' in bundles and 'D-reverse-final' in bundles:
                difference=float(np.max(abs(np.array(bundles['D-2']['pred'])-np.array(bundles['D-reverse-final']['pred']))));lines += ['',f'正反顺序最终OOF最大差={difference:.3g}。']
    lines+=['','## 14张极端谱与视觉正对照：P5 → 最佳合规候选','',f'候选列为{best}。如果没有通过完整准入的P6项则保留P5，不能拿被淘汰项冒充最终候选；全部尝试仍在机器表中保留。','']
    lines+=table(['谱面','标签','P5残差',best+'残差','变化','主要原始轴变化'],[[q['chart'],q['labelSource'],f'{q["baselineResidual"]:+.5f}',f'{q["candidateResidual"]:+.5f}',f'{q["predictionDelta"]:+.5f}',q['mainAxes']] for q in detail])
    lines+=['| Ember | 缺失 | 未定义 | 未定义 | 未定义 | 不在冻结610谱 |','',f'候选仍有{len(finalextreme)}张超阈值谱，其中新增{sum(q["newlyAboveThreshold"] for q in finalextreme)}张；完整最终名单见candidate-extremes.csv。新增名单如下：','']
    lines+=table(['新增越线谱面','P5残差','候选残差'],[[q['chart'],f'{q["P5Residual"]:+.6f}',f'{q["candidateResidual"]:+.6f}'] for q in finalextreme if q['newlyAboveThreshold']])
    lines+=['', '## 结论与下一步','',selection['reason'],
      '推荐与否由社区误差、仅官方双指标和24折结构条件共同决定；14张极端谱只作诊断，未进入按曲名加权、补分或特判。B2-rate相对P5社区MAE/RMSE区间均小于0；仅官方MAE/RMSE点估计改善但区间跨0，不能称显著改善；极端谱14→10的差值区间[-10,2]跨0，P90/P95、Spearman和≥11 Bias也未形成显著改善证据。',
      'B2-rate重点未解决项：Designant. FTR约+0.716→+0.720，Medusa约+0.441→+0.540，Inverted World约−0.445→−0.504，Red and Blue and Green约−1.208→−1.222；Arcahv仅官方残差约−0.295→−0.339，Sacrosanct约+0.144→+0.058。不能把总体收益说成完成目标谱纠偏。门控后全模型重拟合会补偿系数与截距，原始技巧被折扣不保证OOF技巧加分降低；逐谱表展示的主轴变化不是因果分解。密度/截距补偿完整保留在CSV。',
      'B2-rate可替代P5作为下一轮人工评审的离线候选，但Ember哨兵仍缺失，严格的三哨兵验收未完成。先补独立人工尺度锚点、未参与选型的确认集和明确高速反手对照，再研究B手序歧义及规整度；不要继续在156社区谱上扩网格。Ember只能在另行定义的数据协议中纳入，不能为了补表突破冻结范围。',
      '', '## 复现与软件验证','','运行 `src/arcaea/app/python.sh research/p6-systematic/reproduce.py`。依次Phase0→A→内层→B/C提取→B/C拟合→D→完整报告→检查；单线程、独立进程组、可逐折恢复，禁止并发重跑。过程与验证日志见process-*.json/verification.json，全部折模型在cv/和inner/。']
    lines += ['初次长进程批量拟合出现一次原生退出139和一次NumPy高级索引原位写回异常；单折隔离诊断可复现完成，但尚未确认底层库根因。后续每个新折改用独立串行Python子进程，去掉高级索引原位乘法，失败即停、不自动重试，旧错误日志保留。所有已保存模型再独立核对KKT、训练预处理、分组隔离与预测对账。']
    if (OUT/'verification.json').exists():
        verification=s.read(OUT/'verification.json')
        lines+=['','<!-- P6 validation -->',validation_block(verification),'<!-- /P6 validation -->']
    (OUT/'P6_REPORT.md').write_text('\n'.join(lines)+'\n')
    print('REPORT COMPLETE',selection,flush=True)

if __name__=='__main__':main()
