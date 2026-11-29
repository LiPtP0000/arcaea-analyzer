"""Paired song-family bootstrap, support/target tables and exportable figures."""
from rebuild import *
from refine import register

METRICS=['communityMAE','communityRMSE','communitySpearman','highBias','officialMAE']

def write_csv(path,records):
    if not records:return
    with path.open('w') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(records[0]));writer.writeheader();writer.writerows(records)

def summarize_support(bundle):
    records=bundle['foldSupport'];mean=np.mean([r['mean'] for r in records],axis=0)
    span=np.mean([r['span'] for r in records],axis=0);variance=np.mean([r['variance'] for r in records],axis=0)
    zero=np.sum([r['zeroSpan'] for r in records],axis=0);constant=np.sum([r['effectiveZero'] for r in records],axis=0)
    return {g:dict(meanContribution=float(mean[j]),meanSpan=float(span[j]),spanShare=float(span[j]/span.sum()),
                   marginalVariance=float(variance[j]),marginalVarianceShare=float(variance[j]/variance.sum()),
                   effectiveZeroFolds=int(zero[j]),constantFolds=int(constant[j])) for j,g in enumerate(GROUPS)}

def bootstrap(rows,bundles):
    names=list(bundles);pred=np.array([bundles[n]['pred'] for n in names])
    y=np.array([r['community'] if r['community'] is not None else r['official'] for r in rows]);c=np.array([r['community'] is not None for r in rows]);g=np.array([r['group'] for r in rows])
    result={};draws={}
    for label,mask,kind in [('communityMAE',c,'mae'),('communityRMSE',c,'rmse'),('communitySpearman',c,'rho'),('highBias',c&(y>=11),'bias'),('officialMAE',~c,'mae')]:
        ix=np.flatnonzero(mask);blocks=[ix[g[ix]==group] for group in sorted(set(g[ix]))];rng=np.random.default_rng(931)
        def stat(ii):
            e=pred[:,ii]-y[ii]
            if kind=='mae':return abs(e).mean(1)
            if kind=='rmse':return np.sqrt((e*e).mean(1))
            if kind=='bias':return e.mean(1)
            ranks=rankdata(np.vstack([pred[:,ii],y[ii]]),axis=1)
            return np.corrcoef(ranks)[:-1,-1]
        point=stat(ix);b=[]
        for _ in range(3000):b.append(stat(np.concatenate([blocks[i] for i in rng.integers(len(blocks),size=len(blocks))])))
        b=np.array(b);draws[label]=b
        ci=np.nanquantile(b,[.025,.975],axis=0);delta=np.nanquantile(b-b[:,0:1],[.025,.975],axis=0)
        result[label]={name:dict(value=float(point[j]),ci95=ci[:,j].tolist(),deltaVsP2=float(point[j]-point[0]),pairedDeltaCI95=delta[:,j].tolist()) for j,name in enumerate(names)}
        print('bootstrap',label,flush=True)
    adjacent=[('balance-medium','balance-0'),('technique','balance-medium'),('bonus','technique'),
              ('tail-visual','balance-medium'),('full-medium','bonus'),('split-bonus','full-medium'),
              ('split-no-tail','technique'),('full-center1','full-medium'),('full-center4','full-medium'),
              ('split-center1','split-bonus'),('split-center4','split-bonus')]
    adjacent += [(n,'split-bonus' if n.startswith('split') else 'full-medium') for n in ('split-center02','split-center025','split-center0275','split-center03','split-center035','split-center05','full-center035','full-center05')]
    steps={}
    for name,parent in adjacent:
        if name not in bundles:continue
        i=names.index(name);j=names.index(parent)
        steps[name]=dict(parent=parent,metrics={m:dict(delta=result[m][name]['value']-result[m][parent]['value'],pairedCI95=np.nanquantile(draws[m][:,i]-draws[m][:,j],[.025,.975]).tolist()) for m in METRICS})
    return result,steps

def main():
    register();rows,parent=setup();ids=[r['id'] for r in rows];names=['P2']+[n for n in VARIANTS if (OUT/(n+'.json')).exists()]
    bundles={n:s.read(OUT/(n+'.json')) for n in names};support={n:summarize_support(b) for n,b in bundles.items()}
    metrics,steps=bootstrap(rows,bundles);baseline=support['P2']['density']['spanShare'];gates={}
    for n in names[1:]:
        m={k:metrics[k][n]['value'] for k in METRICS};ss=support[n]
        gates[n]=dict(communityMAE=m['communityMAE']<=metrics['communityMAE']['P2']['value']+1e-9,
                      communityRMSE=m['communityRMSE']<=metrics['communityRMSE']['P2']['value']+1e-9,
                      highBias=abs(m['highBias'])<=.8*abs(metrics['highBias']['P2']['value']),
                      densitySpan=ss['density']['spanShare']<=.8*baseline,
                      allRadarActive=all(ss[g]['effectiveZeroFolds']==0 for g in RADAR),
                      bonusActiveEveryFold=ss['bonus']['constantFolds']==0)
        gates[n]['passed']=all(gates[n].values())
    eligible=[n for n in names[1:] if gates[n]['passed']]
    # The fully combined candidates are kept distinct from useful partial axes.
    full=[n for n in names[1:] if n.startswith(('full-','split-')) and n!='split-no-tail']
    chosen=min(eligible,key=lambda n:(support[n]['density']['spanShare'],metrics['communityMAE'][n]['value'])) if eligible else None
    required=('communityMAE','communityRMSE','highBias','densitySpan','allRadarActive','bonusActiveEveryFold')
    diagnostic=min(full,key=lambda n:(sum(not gates[n][k] for k in ('communityMAE','communityRMSE')),
                    sum(not gates[n][k] for k in required),support[n]['density']['spanShare'],metrics['communityMAE'][n]['value']))
    reference=chosen or diagnostic
    table=[]
    for n in names:
        row=dict(variant=n)
        for m in METRICS:
            q=metrics[m][n];row.update({m:q['value'],m+'DeltaVsP2':q['deltaVsP2'],m+'DeltaCI95Low':q['pairedDeltaCI95'][0],m+'DeltaCI95High':q['pairedDeltaCI95'][1]})
        row.update(densitySpanShare=support[n]['density']['spanShare'],densityVarianceShare=support[n]['density']['marginalVarianceShare'],
                   radarZeroFolds=sum(support[n][g]['effectiveZeroFolds'] for g in RADAR),bonusZeroFolds=support[n]['bonus']['constantFolds'],
                   passed=gates.get(n,{}).get('passed',False));table.append(row)
    axis_table=[dict(variant=n,axis=g,label=LABELS[g],**support[n][g]) for n in names for g in GROUPS]
    y=np.array([r['community'] if r['community'] is not None else r['official'] for r in rows]);c=np.array([r['community'] is not None for r in rows])
    old=np.array(bundles['P2']['pred']);new=np.array(bundles[reference]['pred']);ac=np.array(bundles['P2']['contributions']);bc=np.array(bundles[reference]['contributions'])
    allcharts=[]
    for i,r in enumerate(rows):
        q=dict(id=ids[i],title=r['title'],target=float(y[i]),targetKind='community' if c[i] else 'officialOnly',
               P2Residual=float(old[i]-y[i]),candidateResidual=float(new[i]-y[i]),
               predictionDelta=float(new[i]-old[i]),absoluteErrorDelta=float(abs(new[i]-y[i])-abs(old[i]-y[i])),
               P2Intercept=bundles['P2']['intercepts'][i],candidateIntercept=bundles[reference]['intercepts'][i],
               P2Contributions=dict(zip(GROUPS,ac[i].tolist())),candidateContributions=dict(zip(GROUPS,bc[i].tolist())),
               contributionDelta=dict(zip(GROUPS,(bc[i]-ac[i]).tolist())))
        q['allVariantResiduals']={n:float(bundles[n]['pred'][i]-y[i]) for n in names}
        allcharts.append(q)
    targets=[q for q in allcharts if q['id'] in TARGETS]
    community=[q for q in allcharts if q['targetKind']=='community']
    top=dict(P2Worst15=sorted(community,key=lambda q:-abs(q['P2Residual']))[:15],candidateWorst15=sorted(community,key=lambda q:-abs(q['candidateResidual']))[:15],
             mostImproved15=sorted(community,key=lambda q:q['absoluteErrorDelta'])[:15],mostWorsened15=sorted(community,key=lambda q:-q['absoluteErrorDelta'])[:15])
    # Four-objective Pareto frontier, independent of any hard-gate decision.
    pareto=[]
    costs={n:np.array([metrics['communityMAE'][n]['value'],metrics['communityRMSE'][n]['value'],abs(metrics['highBias'][n]['value']),support[n]['density']['spanShare']]) for n in names}
    for n in names:
        if not any(np.all(costs[o]<=costs[n]+1e-12) and np.any(costs[o]<costs[n]-1e-12) for o in names if o!=n):pareto.append(n)
    # Raw feature distribution and label-free conditional correlation audit.
    features=s.read(OUT/'features.json');correlation={}
    for key in ('tech_side','tech_crowd','tech_event'):
        xx=np.log1p([[features[cid][k] for k in ('input_rate','aim_pure',key)] for cid in ids])
        correlation[key]=dict(densitySpearman=float(spearmanr(xx[:,0],xx[:,2]).statistic),aimSpearman=float(spearmanr(xx[:,1],xx[:,2]).statistic),
                              scope='Descriptive full-development correlation; no orthogonalization or causal-identification claim')
    activation={}
    for n in names[1:]:
        if not VARIANTS[n]['bonus']:continue
        records=bundles[n]['bonusGates'];activation[n]=dict(trainingRange=[min(r['trainingActivation'] for r in records),max(r['trainingActivation'] for r in records)],
                    meanTestActivation=float(np.mean([r['testActivation'] for r in records])),
                    oofPositiveContributionFraction=float(np.mean(np.array(bundles[n]['contributions'])[:,1]>1e-7)),
                    constantFolds=support[n]['bonus']['constantFolds'])
    result=dict(scope='Repeated development OOF, 610 charts, 156 community labels, no fresh independent validation',names=names,
                metrics=metrics,stepwiseAblations=steps,support=support,hardGates=gates,passed=bool(eligible),eligible=eligible,
                selected=chosen,diagnosticCandidate=diagnostic,reportedCandidate=reference,pareto=pareto,
                targets=targets,top15=top,bonusActivation=activation,featureCorrelations=correlation,
                bootstrap='3000 paired song/version-family draws per metric, seed931; averaged 3-seed OOF',
                spans='Mean training-fold grouped q95-q05; span shares ratio of mean spans. Covariances are not assigned to axes.',
                zeroDefinition='Effective zero: grouped training q95-q05 <1e-7. Constant: entire grouped training range <1e-7.',
                frontEndSynced=False)
    result['selectionPolicy']='Among fully eligible candidates minimize density span share then MAE. If none, report a fully combined diagnostic with no accuracy failures, fewest total gate failures, then minimum density span share; never publish it.'
    s.write(OUT/'results.json',result);s.write(OUT/'chart-errors.json',allcharts)
    ff,mapping,state=inputs(s.read(OUT/'features.json'),ids,np.ones(len(rows),bool),reference)
    model=fit(ff,rows,np.ones(len(rows),bool),parent,mapping,VARIANTS[reference])
    model.update(featureVersion=geo.VERSION,inputTransform=dict(tailSqrt=VARIANTS[reference]['tail'],
                 technique=VARIANTS[reference]['tech'],bonus=VARIANTS[reference]['bonus'],**state),
                 fittedVariant=reference,scope='Full610 development refit; OOF metrics use fold models only',
                 publicationEligible=False,developmentGatePassed=bool(eligible))
    s.write(OUT/('candidate.json' if chosen else 'diagnostic-model.json'),model)
    write_csv(OUT/'ablation-pareto.csv',table);write_csv(OUT/'axis-support.csv',axis_table)
    feature_support=[]
    for n in names:
        collected={}
        paths=sorted((p2.BASE/'cv/P2').glob('*.json')) if n=='P2' else sorted((OUT/'cv'/n).glob('*.json'))
        for path in paths:
            rec=s.read(path);items=rec.get('featureSupport',{})
            if n=='P2':
                b=rec['model'];xx=[features[cid] for cid in rec['trainIds']]
                terms=ind.design(ind.matrix(xx,b['features']),b)*b['parameters'];k=len(b['features']);parts=terms[:,1:k+1]+terms[:,k+1:]
                items={key:dict(meanContribution=float(parts[:,j].mean()),span=float(np.quantile(parts[:,j],.95)-np.quantile(parts[:,j],.05))) for j,key in enumerate(b['features'])}
            for key,q in items.items():collected.setdefault(key,[]).append(q)
        for key,items in collected.items():
            feature_support.append(dict(variant=n,feature=key,meanContribution=float(np.mean([q['meanContribution'] for q in items])),
                                        meanSpan=float(np.mean([q['span'] for q in items]))))
    write_csv(OUT/'feature-support.csv',feature_support)
    result['featureSupport']=feature_support;s.write(OUT/'results.json',result)
    flat=[]
    for q in allcharts:
        row={k:v for k,v in q.items() if not isinstance(v,dict)}
        for prefix,key in [('P2','P2Contributions'),('candidate','candidateContributions'),('delta','contributionDelta')]:
            row.update({prefix+'_'+g:q[key][g] for g in GROUPS})
        flat.append(row)
    write_csv(OUT/'chart-errors.csv',flat);write_csv(OUT/'targets.csv',[q for q in flat if q['id'] in TARGETS])
    write_csv(OUT/'top15-changes.csv',[dict(list=name,rank=i+1,**next(r for r in flat if r['id']==q['id'])) for name,items in top.items() for i,q in enumerate(items)])
    render(result,table,targets)
    plot(result,table)

def render(result,table,targets):
    ref=result['reportedCandidate'];metrics=result['metrics'];ss=result['support'][ref]
    lines=['# 模型 A 十项需求体系重构：开发实验报告','',
           '**验收结果：'+('通过本轮开发硬闸门。' if result['passed'] else '未通过全部硬闸门，不同步线上模型和前端。')+'**',
           '',f'报告候选：`{ref}`；完整扫描和逐步消融均保留。610 张开发谱中社区标签 156 张，≥11 仅 18 张，另 454 张使用官方标签。沿用 P2 的 3 seeds × 8 folds 和歌曲/版本家族分组。所有尺度、节点、Bonus 阈值均只在训练折内拟合。',
           '', '## Pareto 与消融', '',
           'MAE、RMSE、Bias 越接近 0 越好；Spearman 越大越好。密度份额为“输入率＋双指占用”合组贡献的 P95−P5 / 十组跨度之和。', '',
           '| 版本 | MAE | RMSE | Spearman | ≥11 Bias | 仅官方 MAE | 密度跨度份额 | 八轴零折合计 | Bonus 常数折 |',
           '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for q in table:
        lines.append(f'| {q["variant"]} | {q["communityMAE"]:.6f} | {q["communityRMSE"]:.6f} | {q["communitySpearman"]:.6f} | {q["highBias"]:+.6f} | {q["officialMAE"]:.6f} | {q["densitySpanShare"]:.2%} | {q["radarZeroFolds"]} | {q["bonusZeroFolds"]} |')
    lines+=['','四目标 Pareto 前沿：'+', '.join('`'+n+'`' for n in result['pareto'])+'。这不是独立验证；补充扫描在初轮结果后声明，协议单独保存。',
            '',f'`{ref}` 对 P2 的配对歌曲组 bootstrap 差值（3,000 次，95% 区间）：','',
            '| 指标 | 差值 | 95% 区间 |','|---|---:|---|']
    for m in METRICS:
        q=metrics[m][ref];lines.append(f'| {m} | {q["deltaVsP2"]:+.6f} | [{q["pairedDeltaCI95"][0]:+.6f}, {q["pairedDeltaCI95"][1]:+.6f}] |')
    lines+=['','所有版本的各指标绝对区间、对 P2 差值区间见 `results.json` 与 `ablation-pareto.csv`；相邻步骤的配对差值见 `stepwiseAblations`。官方 7.x 训练仍用 [7,8] 区间损失，表中官方 MAE 沿用 P2 的点标签统计，不能解读为 7.x 精确标定。',
            '', '## 十项支撑', '',
            '| 项目 | 24 折平均贡献 | 平均跨度 | 跨度份额 | 边际方差份额 | 有效零贡献折 | 常数折 |',
            '|---|---:|---:|---:|---:|---:|---:|']
    for g in GROUPS:
        q=ss[g];lines.append(f'| {LABELS[g]} | {q["meanContribution"]:.6f} | {q["meanSpan"]:.6f} | {q["spanShare"]:.2%} | {q["marginalVarianceShare"]:.2%} | {q["effectiveZeroFolds"]}/24 | {q["constantFolds"]}/24 |')
    lines+=['','有效零贡献折定义为训练折分组贡献 P95−P5 < 1e−7，另列全取值范围 < 1e−7 的常数折。稀疏 Bonus 低于 5% 激活时，两者可能不同。边际方差份额是各组自身方差 / 各组方差之和，未分摊协方差；不能解释为因果重要性。小正值也不等于显著有效性，须结合跨度大小、消融与区间判断。',
            '', '## 标志谱与误差', '',
            '| 谱面 | P2 残差 | 候选残差 | 绝对误差变化 |', '|---|---:|---:|---:|']
    for q in targets:lines.append(f'| {q["title"]} {q["id"].split(":")[-1]} | {q["P2Residual"]:+.6f} | {q["candidateResidual"]:+.6f} | {q["absoluteErrorDelta"]:+.6f} |')
    lines+=['','所有标志谱逐轴 P2/候选/变化、截距和各版本残差见 `targets.csv`、`results.json.targets`。Top 15 同时提供 P2 最差、候选最差、改善最大、恶化最大四组，见 `top15-changes.csv`，避免只展示获益谱。','',
            '## 微观证据与特征边界','',
            '技巧分为越界/交叉、两手空间拥挤、实际动作时刻构型三个子项，归为一个常规维度；定位去掉旧跨手乘子，保留纯距离与可用时间。新技巧三个子项在 610 张谱上都非零，但仅描述导出路径和有边界的直线空中转移，不声称还原反手角度、真实手腕姿态或精确防串蛇余量。与密度/定位的相关性另存，未声称严格统计正交。','',
            '四张重点欠估谱与其他标志谱各选三个最强、不重叠的 4s 窗，记录起落、指间相对位移、跨手几何、B 的原始 Ergo 暴露和最大路径段速度，见 `micro.json`、`micro-fingers.csv`。高段速度可能来自分段路径插值；合法覆盖不等于打法最优。未重跑 B，不能用本次数据排除求解器过度简化或过度复杂。','',
            'Arc 新口径降低规整长拉蛇的基础权重，额外考虑折返、接蛇和另一手点按；保留 Twilight 54–58s 固定窗口。爆发、滚动、遮挡用 sqrt 原量凹压缩，并惩罚上段斜率。旧 clear-lead 子项在整合版移除。视觉仍来自 P2 冻结投影代理，未实现完整官方相机/场景渲染。','',
            'Bonus 直接统计真实接触起落的短窗事件和动态相对位移，不使用持续占用秒数或旧的联合高压。初轮将两项合成 max；补充试验改为两个独立非负子项，分组展示为同一个外置 Bonus。始终为双指的执行不会激活。若优化器仍压零，说明在当前特征、标签与其他轴条件下缺乏稳定的增量信号，不能靠强制加分掩盖。','',
            '## 硬闸门与风险','',
            '在精度不恶化之外，本轮预先将“显著降低密度份额”操作化为至少下降 20%，“高段明显收敛”为 |Bias| 至少下降 20%；八常规轴要求各 0/24 有效零折，Bonus 另要求 0/24 常数折。逐项判定如下：','',
            '```json',s.json.dumps(result['hardGates'][ref],ensure_ascii=False,indent=2),'```','',
            '单纯加大去密度约束会损失预测精度，不能把贡献重分配当成物理有效性证据。正则拉起的轴是否有独立解释力仍需后续人工片段比较；当前只有开发集反复探索，没有新增外部有效性证据。配对区间未作多重搜索校正，不能当作扫描后确认性显著性检验。≥11 样本只有 18 张，Bias 与 Bonus 稳定性尤需保守。','',
            '## 前端与复现','',
            '本轮保留 `models/active.json`、现有模型与八维 UI。只有全部硬闸门通过后，才进入发布候选评审：八轴移除多指、加入技巧，读谱改名视觉；密度与 Bonus 单列；统一贡献与单位映射、解释卡、分档尺度和逐段数据接口；零边际占比保持未定义；AFF 独立横轴沿用原定义，禁止从最终预测反推。','',
            '本次仅在根公式目录与 config 增加显式研究条目，不改现行公式选择；研究模型的尺度、节点、阈值、系数均保存在各折模型中。完整验证记录见 `verification.json`、测试日志。','',
            '```sh','src/arcaea/app/python.sh research/ten-domain-rebuild/rebuild.py extract',
            'src/arcaea/app/python.sh research/ten-domain-rebuild/micro.py',
            'src/arcaea/app/python.sh research/ten-domain-rebuild/rebuild.py fit',
            'src/arcaea/app/python.sh research/ten-domain-rebuild/followup.py',
            'src/arcaea/app/python.sh research/ten-domain-rebuild/refine.py',
            'src/arcaea/app/python.sh research/ten-domain-rebuild/refine.py --boundary',
            'src/arcaea/app/python.sh research/ten-domain-rebuild/verify.py',
            'src/arcaea/app/python.sh research/ten-domain-rebuild/test_rebuild.py',
            'src/arcaea/app/python.sh research/ten-domain-rebuild/report.py',
            'npm test','npm run test:research','npm run check:formulas','```','']
    act=result['bonusActivation'].get(ref)
    activation_note=(f'最终候选 Bonus 的原始特征训练折触发率为 {act["trainingRange"][0]:.2%}–{act["trainingRange"][1]:.2%}，测试折平均触发率 {act["meanTestActivation"]:.2%}；平均 OOF 实际贡献 >1e−7 的谱面比例为 {act["oofPositiveContributionFraction"]:.2%}。原始门槛与拟合后真正获分的范围分别报告。' if act else '')
    detail=[activation_note,'','## 密度底座子项对账','',
            '综合密度包含输入率与双指占用；既报告合组份额，也单列原输入率，避免仅靠分母扩大制造“去密度”表象。','',
            '| 子项 | P2 平均贡献 | 候选平均贡献 | P2 平均跨度 | 候选平均跨度 |','|---|---:|---:|---:|---:|']
    for key in ('input_rate','occupation_two'):
        a=next(q for q in result['featureSupport'] if q['variant']=='P2' and q['feature']==key)
        b=next(q for q in result['featureSupport'] if q['variant']==ref and q['feature']==key)
        detail.append(f'| {key} | {a["meanContribution"]:.5f} | {b["meanContribution"]:.5f} | {a["meanSpan"]:.5f} | {b["meanSpan"]:.5f} |')
    detail+=['','## 四张欠估谱的微观结论','',
      '| 谱面 | 实际手指数峰值 | B 越界暴露 | B 交叉暴露 | 技巧事件原量 | P2 残差 | +技巧残差 | 完整候选残差 |',
      '|---|---:|---:|---:|---:|---:|---:|---:|']
    micro=s.read(OUT/'micro.json')
    for cid in TARGETS[:4]:
        m=micro[cid];a=m['audit'];q=next(q for q in result['targets'] if q['id']==cid);e=a['ergonomics']
        detail.append(f'| {m["title"]} | {a["peakFingers"]} | {e["baseIndexSideExposureCoordinateSquaredSeconds"]:.3f} | {e["estimatedIndexCrossingCoordinateSquaredSeconds"]:.3f} | {m["features"]["tech_event"]:.3f} | {q["P2Residual"]:+.4f} | {q["allVariantResiduals"]["technique"]:+.4f} | {q["candidateResidual"]:+.4f} |')
    detail+=['','这四张 B 均为双指计划，没有已采用的多指 Ergo 片段；同手双指相对位移为 0，不能给它们补造多指构型证据。越界/交叉的几何暴露均明确存在，是真实导出计划里可测的配置负担。B 越界/交叉暴露单位为坐标平方×秒，仅诊断，不直接作为拟合标签。','']
    for cid in TARGETS[:4]:
        m=micro[cid];q=m['periods'][0];downs=sum(v['downs'] for v in q['fingers'].values());travel=sum(v['pathDistance'] for v in q['fingers'].values())
        peak=max(v['maximumSegmentSpeed'] for v in q['contactPathJumps'])
        detail.append(f'- {m["title"]}：强构型窗口 {q["startSeconds"]:.3f}–{q["endSeconds"]:.3f}s，{downs} 次接触起落中的按下，接触内路径长 {travel:.3f}；窗口相交接触的最高路径段速度 {peak:.1f} 坐标/s（该接触的全路径峰值，未限于窗口内部）。')
    detail+=['','这些数值说明 B 计划中仍有构型负担，不支持“B 已完全抹掉难点”的说法；数百至上千坐标/s 的段峰值也提示路径插值尖峰或不自然绕行。没有替代 B 打法与人工逐段确认，本轮不能判断这些尖峰是必要动作，亦不能据此宣称 B 过度复杂或已解决过度简化。','',
             '## 长尾与视觉的实际变化','',
             '| 谱面 | 被检查轴 | P2 轴贡献 | 完整候选轴贡献 | P2 残差 | 候选残差 |',
             '|---|---|---:|---:|---:|---:|']
    for cid,g in [('designant:future','burst'),('tasogare:eternal','arc'),('aethercrest:future','arc'),('viyellastears:future','visual'),('astralquant:future','visual')]:
        q=next(q for q in result['targets'] if q['id']==cid)
        detail.append(f'| {q["title"]} | {LABELS[g]} | {q["P2Contributions"][g]:.4f} | {q["candidateContributions"][g]:.4f} | {q["P2Residual"]:+.4f} | {q["candidateResidual"]:+.4f} |')
    detail+=['','上述为重新拟合后的分组贡献，不把轴贡献变化单独当作误差的因果分解；截距和其他轴也同时变化。Twilight 精确 [54,58)s 为 6 按4放；P2 起始接触锚定的 [54.077,58.077)s 为 5 按4放。边界差来自 54.072s 的一次按下，不改时间戳来凑数。两种窗口都保存在微观 JSON 中。','',
             '技巧与密度/纯定位的全开发集 Spearman 相关性：','',
             '| 特征 | 与综合密度输入率 | 与纯定位 |','|---|---:|---:|']
    for key,q in result['featureCorrelations'].items():detail.append(f'| {key} | {q["densitySpearman"]:.3f} | {q["aimSpearman"]:.3f} |')
    detail+=['','这些是描述性相关性，非“正交已证明”；新增几何轴是否被共线吞噬还需结合逐步消融与跨折系数。当前拥挤标量实际包含双手距离的指数项，以及 >2 指区间的同手相对位移；没有另外加入同手静态间距项。初轮特征定义文字中的 same-hand pair close-contact 是范围描述，不代表已实现独立的同手防碰撞项。精确防误触/防串蛇余量仍缺导出证据，不能把这一代理当成已验证的判定间距。','']
    at=lines.index('## 硬闸门与风险');lines[at:at]=detail
    if result['passed']:
        at=lines.index('本次仅在根公式目录与 config 增加显式研究条目，不改现行公式选择；研究模型的尺度、节点、阈值、系数均保存在各折模型中。完整验证记录见 `verification.json`、测试日志。')
        lines[at:at]=['下一步同步清单：','',
          '- `web/independent-a/app.mjs`：更新 `ASPECT_META`、标题、颜色、解释和研究候选的训练尺度；移出多指，加入技巧，读谱更名视觉；避免直接复用旧分档常数。',
          '- `src/arcaea/app/independent_frontend.py` 及模型输出接口：提供十组映射、外置密度/Bonus、触发证据、技巧子项和统一贡献总账；对双指 Bonus 0 明确显示未触发。',
          '- `web/independent-a/index.html` 与样式：增加两项独立展示区；雷达仅取八常规轴，保留量纲与未定义值提示。',
          '- `formula-catalog.mjs`、`config/formulas.json` 与解释页：从显式候选读取参数，连接本次已审查公式卡；保留 AFF 独立横轴和逐谱局部敏感度/分组趋势，零边际占比未定义。',
          '- `tests/app/test_independent_frontend.py` 与浏览器回归：覆盖八轴顺序、双指不触发、真正多指触发、外置项加总、标志谱时间对齐；再评估是否更新部署模型选择。','']
    (OUT/'REPORT.md').write_text('\n'.join(lines))

def plot(result,table):
    os.environ.setdefault('MPLCONFIGDIR',str(OUT/'matplotlib-cache'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size':9})
    fig,axes=plt.subplots(1,3,figsize=(14,4.2))
    for ax,key,label in zip(axes,['communityMAE','communityRMSE','highBias'],['Community MAE','Community RMSE','Community >=11 bias']):
        for family,color in [(['balance-0','balance-light','balance-medium','balance-strong'],'#e07a37'),
                             (['full-unregularized','full-light','full-medium','full-strong'],'#307f9e')]:
            curve=[q for name in family for q in table if q['variant']==name]
            ax.plot([q['densitySpanShare']*100 for q in curve],[q[key] for q in curve],lw=1,alpha=.65,color=color,
                    label='Balance-only scan' if family[0]=='balance-0' else 'Full-feature scan')
        for q in table:
            color='black' if q['variant']=='P2' else '#e07a37' if q['variant'].startswith('balance') else '#307f9e'
            ax.scatter(q['densitySpanShare']*100,q[key],s=28,color=color)
            if q['variant'] in ('P2','balance-strong','technique',result['reportedCandidate'],'full-unregularized'):
                ax.annotate(q['variant'],(q['densitySpanShare']*100,q[key]),xytext=(3,4),textcoords='offset points',fontsize=7)
        ax.axhline(result['metrics'][key]['P2']['value'],ls='--',color='grey',lw=.8)
        ax.set(xlabel='Density grouped span share (%)',ylabel=label);ax.grid(alpha=.2)
    axes[0].legend(fontsize=7)
    fig.suptitle('P2 vs ten-domain development experiments (OOF; no deployment)');fig.tight_layout()
    fig.savefig(OUT/'pareto.svg');fig.savefig(OUT/'pareto.png',dpi=160);plt.close(fig)
if __name__=='__main__':main()
