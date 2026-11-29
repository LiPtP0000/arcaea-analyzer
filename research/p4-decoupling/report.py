"""Exploratory song-family paired bootstrap, 3000 draws; no deployment."""
from experiment import *
from scipy.stats import rankdata,spearmanr
import csv
METRICS=['communityMAE','communityRMSE','communitySpearman','highBias','officialMAE']

def csvwrite(name,rows):
    with (OUT/name).open('w') as stream:
        w=csv.DictWriter(stream,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

def support(b):
    q=b['foldSupport'];span=np.mean([r['span'] for r in q],0);var=np.mean([r['variance'] for r in q],0)
    return {g:dict(mean=float(np.mean([r['mean'][j] for r in q])),span=float(span[j]),spanShare=float(span[j]/span.sum()),varianceShare=float(var[j]/var.sum()),
                   effectiveZeroFolds=None if g=='bonus' else int(sum(r['zeroSpan'][j] for r in q)),constantFolds=int(sum(r['effectiveZero'][j] for r in q))) for j,g in enumerate(r.GROUPS)}

def boot(rows,bundles):
    names=list(bundles);pred=np.array([b['pred'] for b in bundles.values()]);y=np.array([q['community'] if q['community'] is not None else q['official'] for q in rows]);c=np.array([q['community'] is not None for q in rows]);groups=np.array([q['group'] for q in rows]);result={};comparisons={}
    pairs=[(n,ref) for n in VARIANTS for ref in ['P2','full-unregularized','full-light']]
    pairs += [('arc-fix','base-tech-split'),('new-coord','arc-fix'),('combined-unregularized','new-coord')]
    pairs += [(n,'combined-unregularized') for n in VARIANTS if n.startswith('drop-')]
    for metric,mask in [('communityMAE',c),('communityRMSE',c),('communitySpearman',c),('highBias',c&(y>=11)),('officialMAE',~c)]:
        ix=np.flatnonzero(mask);blocks=[ix[groups[ix]==g] for g in sorted(set(groups[ix]))];rng=np.random.default_rng(931)
        def stat(ii):
            e=pred[:,ii]-y[ii]
            if metric.endswith('MAE'):return abs(e).mean(1)
            if metric.endswith('RMSE'):return np.sqrt((e*e).mean(1))
            if metric=='highBias':return e.mean(1)
            ranks=rankdata(np.vstack([pred[:,ii],y[ii]]),axis=1);return np.corrcoef(ranks)[:-1,-1]
        point=stat(ix);draw=np.array([stat(np.concatenate([blocks[i] for i in rng.integers(len(blocks),size=len(blocks))])) for _ in range(3000)])
        ci=np.nanquantile(draw,[.025,.975],axis=0)
        result[metric]={n:dict(value=float(point[j]),ci95=ci[:,j].tolist()) for j,n in enumerate(names)}
        for name,ref in pairs:
            i=names.index(name);j=names.index(ref)
            comparisons.setdefault(name+' vs '+ref,{})[metric]=dict(delta=float(point[i]-point[j]),ci95=np.nanquantile(draw[:,i]-draw[:,j],[.025,.975]).tolist())
    return result,comparisons

def bonus_components(name,features,ids):
    parts=np.zeros((len(ids),2));activation=np.zeros(len(ids),bool);constants=np.zeros(2,int)
    for path in (OUT/'cv'/name).glob('*.json'):
        rec=s.read(path);train=np.array([cid in rec['trainIds'] for cid in ids]);ff,_,_=inputs(features,ids,train,name);b=rec['model']
        test=[ids.index(cid) for cid in rec['testIds']];terms=ind.design(ind.matrix([ff[i] for i in test],b['features']),b)*b['parameters'];k=len(b['features'])
        trainterms=ind.design(ind.matrix([x for x,tr in zip(ff,train) if tr],b['features']),b)*b['parameters']
        for j,key in enumerate(['bonus_instant','bonus_dynamic_component']):
            col=b['features'].index(key);constants[j]+=np.ptp(trainterms[:,1+col]+trainterms[:,1+k+col])<1e-7
            parts[test,j]+=(terms[:,1+col]+terms[:,1+k+col])/3
        activation[test]|=np.array([ff[i]['bonus_instant']>1e-10 or ff[i]['bonus_dynamic_component']>1e-10 for i in test])
    total=parts.sum(1);trigger=total>1e-7
    def stats(mask):
        v=total[mask];return dict(count=int(mask.sum()),fraction=float(mask.mean()),mean=float(v.mean()) if len(v) else 0.,p90=float(np.quantile(v,.9)) if len(v) else 0.,maximum=float(v.max()) if len(v) else 0.)
    return dict(componentConstantFolds=dict(instant=int(constants[0]),dynamic=int(constants[1])),rawOOFTriggered=stats(activation),actualOOFAwarded=stats(trigger),top10=[dict(id=ids[i],instant=float(parts[i,0]),dynamic=float(parts[i,1]),total=float(total[i])) for i in np.argsort(-total)[:10]]),parts.tolist()

def main():
    configure();rows,parent=setup();ids=[q['id'] for q in rows];features=s.read(OUT/'features.json')
    refs=['P2','full-unregularized','full-light'];bundles={n:s.read((OLD if n!='P2' else OUT)/(n+'.json')) for n in refs}
    bundles.update({n:s.read(OUT/(n+'.json')) for n in VARIANTS});ss={n:support(b) for n,b in bundles.items()}
    metrics,comp=boot(rows,bundles)
    combined=[n for n in VARIANTS if n.startswith('combined-')];chosen=min(combined,key=lambda n:metrics['communityMAE'][n]['value'])
    correlations={key:{ref:float(spearmanr([features[cid][key] for cid in ids],[features[cid][ref] for cid in ids]).statistic) for ref in ['input_rate','aim_pure']} for key in COORD+RHYTHM}
    bonuses={};bonus_parts={}
    for n in VARIANTS:bonuses[n],bonus_parts[n]=bonus_components(n,features,ids)
    targets=[];y=np.array([q['community'] if q['community'] is not None else q['official'] for q in rows])
    # Include P3 center candidate and intermediate techniques for attribution.
    diagnostics={n:s.read(OLD/(n+'.json')) for n in ['technique','tail-visual','split-no-tail','split-bonus','split-center0275']}
    for i,row in enumerate(rows):
        if row['id'] not in r.TARGETS:continue
        variants={}
        for n,b in dict(bundles,**diagnostics).items():
            variants[n]=dict(residual=float(b['pred'][i]-y[i]),intercept=float(b['intercepts'][i]),contributions=dict(zip(r.GROUPS,b['contributions'][i])))
        targets.append(dict(id=row['id'],title=row['title'],label=float(y[i]),variants=variants,
                            raw={k:features[row['id']][k] for k in ['coordination','rhythm','input_rate','aim_pure','arc_control','arc_complex','arc_fixed']+COORD+RHYTHM},
                            bonusComponents={n:bonus_parts[n][i] for n in VARIANTS}))
    gates={n:dict(maeTarget=metrics['communityMAE'][n]['value']<=.206,
                 allFourSignificant=all((comp[n+' vs P2'][m]['ci95'][0]>0 if m=='communitySpearman' else comp[n+' vs P2'][m]['ci95'][1]<0) for m in METRICS if m!='highBias'),
                 allRadarNonzero=all(ss[n][g]['effectiveZeroFolds']==0 for g in r.RADAR),
                 densityLower=ss[n]['density']['spanShare']<ss['P2']['density']['spanShare']) for n in combined}
    result=dict(selectedDiagnostic=chosen,replaceP2=False,metrics=metrics,comparisons=comp,support=ss,correlations=correlations,bonus=bonuses,targets=targets,gates=gates,
                limitations=['Repeated development OOF; not independent validation.','Bootstrap is exploratory and not adjusted for model search.','Root AFF timing can contain SV gimmicks; not an audio-derived perceived beat.','B trajectory interpolation and assignment quality remain unverified.','No anatomical proof or manual physical scale anchors for new features.'],
                protocol='protocol.json',selection='Minimum community MAE among the four prespecified combined settings; no axis share quota')
    s.write(OUT/'results.json',result)
    csvwrite('ablation.csv',[dict(variant=n,**{m:metrics[m][n]['value'] for m in METRICS},densityShare=ss[n]['density']['spanShare'],radarZeroFolds=sum(ss[n][g]['effectiveZeroFolds'] for g in r.RADAR),bonusConstantFolds=ss[n]['bonus']['constantFolds']) for n in bundles])
    csvwrite('axis-support.csv',[dict(variant=n,axis=g,**v) for n,groups in ss.items() for g,v in groups.items()])
    keys=['input_rate','aim_pure','arc_fixed','tech_side','tech_crowd','tech_event']+COORD+RHYTHM
    matrix=spearmanr(np.array([[features[cid][key] for key in keys] for cid in ids]),axis=0).statistic
    csvwrite('feature-correlation-matrix.csv',[dict(feature=key,**dict(zip(keys,matrix[j].tolist()))) for j,key in enumerate(keys)])
    csvwrite('correlations.csv',[dict(feature=k,**v) for k,v in correlations.items()])
    csvwrite('targets.csv',[dict(id=q['id'],title=q['title'],variant=n,residual=v['residual'],intercept=v['intercept'],**v['contributions']) for q in targets for n,v in q['variants'].items()])
    render(result,bundles,features)

def render(q,bundles,features):
    chosen=q['selectedDiagnostic'];metrics=q['metrics'];ss=q['support'];lines=['# 双手解耦、时序与 Arc 独立消融','',f'**不建议替换 P2。** 四档 combined 中最低 MAE 为 `{chosen}`。线上模型与前端未修改。','',
    '610 张冻结开发谱，156 张社区标签（≥11 仅18张）、454 张仅官方标签。3 seeds × 8 folds，沿用歌曲/版本家族分组；3000 次配对歌曲组 bootstrap，95% 区间。尺度、节点和 Bonus 门槛只用训练折。官方7.x训练使用区间损失，报告官方 MAE 仍沿用点标签。','',
    '| 版本 | MAE | RMSE | Spearman | ≥11 Bias | 官方 MAE | 密度跨度份额 | 八轴零折合计 | Bonus 常数折 |','|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for n in bundles:
        m={k:metrics[k][n]['value'] for k in METRICS};lines.append(f'| {n} | '+ ' | '.join(f'{m[k]:.6f}' for k in METRICS)+f' | {ss[n]["density"]["spanShare"]:.2%} | {sum(ss[n][g]["effectiveZeroFolds"] for g in r.RADAR)} | {ss[n]["bonus"]["constantFolds"]} |')
    lines+=['','② base-tech-split 保留 P2 Arc/协调/节奏，只加技巧、拆分 Bonus、爆发/视觉 sqrt，取消打包斜率重罚。③ arc-fix 替换纯轨迹 Arc；④ new-coord 替换协调；⑤ combined-unregularized 再替换节奏。⑥ 后三档只改变温和均衡 λ（0.002 / 0.01 / 0.02）；不加高段居中。另列三种压缩消融、Arc 独立上段惩罚及六个逐子项去除消融。',
    '', '## 对照与不确定性','', '| 候选相对参照 | 指标 | 差值 | 配对95%区间 |','|---|---|---:|---|']
    for pair,values in q['comparisons'].items():
        if pair.startswith(chosen+' vs ') or pair in ['arc-fix vs base-tech-split','new-coord vs arc-fix','combined-unregularized vs new-coord']:
            for m,v in values.items():lines.append(f'| {pair} | {m} | {v["delta"]:+.6f} | [{v["ci95"][0]:+.6f}, {v["ci95"][1]:+.6f}] |')
    lines+=['','全部版本的绝对区间、双参照及逐步/逐子项配对区间见 results.json。扫描结果仅为开发证据，未做多重比较校正；区间跨0不能称显著有效。','',
    '## 十项支撑','', '| 项目 | 平均贡献 | 平均跨度 | 跨度份额 | 边际方差份额 | 有效零折 | 常数折 |','|---|---:|---:|---:|---:|---:|---:|']
    for g,v in ss[chosen].items():lines.append(f'| {r.LABELS[g]} | {v["mean"]:.6f} | {v["span"]:.6f} | {v["spanShare"]:.2%} | {v["varianceShare"]:.2%} | '+('不适用' if g=='bonus' else str(v['effectiveZeroFolds'])+'/24')+f' | {v["constantFolds"]}/24 |')
    lines+=['','跨度为24个训练折合组贡献 P95−P5 的平均值，份额以平均跨度归一化；边际方差份额不分摊协方差。Bonus 不再用跨度判有效零折，跨度仅作描述。常数折定义为全范围<1e−7。八轴小正值或0零折不等于有力，须结合去除消融与区间。','',
    '## 特征解耦检查','', '| 子项 | 与输入率 Spearman | 与纯定位 Spearman |','|---|---:|---:|']
    for key,v in q['correlations'].items():lines.append(f'| {key} | {v["input_rate"]:.4f} | {v["aim_pure"]:.4f} |')
    lines+=['','物理定义不混用计数器，并不保证统计正交。coord_role_split 用异构持续角色和对侧离散动作份额的几何平均，按活跃时间平均；async 用每动作相位偏离及角色互换比例；运动学用同时接触时归一化速度差，并将同步和镜像设为中性。接触采样125ms可能漏掉短暂并行；归一化仍可能受谱面结构和 B 打法影响。',
    '', '节奏跳变过滤>0.6s休止，转移熵仅在连续乐句内计算。反拍使用开发谱白名单内 AFF 根 timing 的正 BPM 积分，并扣除所有音符包落弱拍的基准比例，使均匀、同样加重的细分连打归零；只读取时钟，不读取谱面几何或标签。不把滚速 timing 必然当成听觉节拍；这仍需人工/音频验证。Arc 移除对侧打点，按追踪时间归一化速度、折返和非线性变化，并加入每追踪秒重接与短蛇比例。',
    '', '## 稀疏 Bonus','', '| 版本 | 实际获分谱数 | 实际获分比例 | 子集平均 | 子集P90 | 子集最大 | 常数折 |','|---|---:|---:|---:|---:|---:|---:|']
    for n,b in q['bonus'].items():
        a=b['actualOOFAwarded'];lines.append(f'| {n} | {a["count"]} | {a["fraction"]:.2%} | {a["mean"]:.6f} | {a["p90"]:.6f} | {a["maximum"]:.6f} | {ss[n]["bonus"]["constantFolds"]}/24 |')
    lines+=['', f'完整无正则模型两个子项常数折：{q["bonus"][chosen]["componentConstantFolds"]}。持续动态子项仍在大多数折被压零；合组常数折为0不能解释为两个子项均已稳定有效。', '', '实际获分按三 seed OOF 平均合组贡献>1e−7定义；另在 JSON 报告原始门槛触发子集（含优化器压零）统计。','', f'`{chosen}` Top10：','', '| 谱面 | 瞬时多指/跳移 | 持续动态多指 | 合计 |','|---|---:|---:|---:|']
    for v in q['bonus'][chosen]['top10']:lines.append(f'| {v["id"]} | {v["instant"]:.6f} | {v["dynamic"]:.6f} | {v["total"]:.6f} |')
    lines+=['', '重点多指谱面（不要求进入Top10）：', '', '| 谱面 | 瞬时子项 | 持续动态子项 | 合计 |','|---|---:|---:|---:|']
    for target in q['targets']:
        if target['id'] in ['testify:beyond','aethercrest:future']:
            a,b=target['bonusComponents'][chosen]
            lines.append(f'| {target["id"]} | {a:.6f} | {b:.6f} | {a+b:.6f} |')
    lines+=['','## 标志谱与瓶颈','', '| 谱面 | P2残差 | P3 full无正则 | P3 full轻 | 本轮完整 |','|---|---:|---:|---:|---:|']
    for t in q['targets']:
        vv=t['variants'];lines.append(f'| {t["title"]} {t["id"]} | '+ ' | '.join(f'{vv[n]["residual"]:+.6f}' for n in ['P2','full-unregularized','full-light',chosen])+' |')
    lines+=['','以下为重拟合后的代数贡献差额，包含截距和其余轴联动，不是单轴因果效应。','']
    for t in q['targets']:
        if t['id'] not in ['aethercrest:future','worldender:beyond','breachoffaith:beyond','nullapophenia:future']:continue
        v=t['variants'];old=v['P2'];new=v['split-center0275'];delta={g:new['contributions'][g]-old['contributions'][g] for g in r.GROUPS}
        lines += [f'### {t["title"]} {t["id"]}', '',f'P3 居中候选相对 P2 残差变化 {new["residual"]-old["residual"]:+.6f}，截距变化 {new["intercept"]-old["intercept"]:+.6f}；各轴变化：'+', '.join(f'{r.LABELS[g]} {d:+.6f}' for g,d in delta.items())+'。',
                  '', '旧协调/节奏原量：'+f'{t["raw"]["coordination"]:.6f} / {t["raw"]["rhythm"]:.6f}；P2贡献：'+f'{old["contributions"]["coordination"]:.6f} / {old["contributions"]["rhythm"]:.6f}。',
                  '', '本轮步骤残差：'+', '.join(f'{n} {v[n]["residual"]:+.6f}' for n in ['base-tech-split','arc-fix','new-coord','combined-unregularized',chosen])+'。',
                  '', f'本轮两个 Bonus 子项（瞬时、持续动态）：{t["bonusComponents"][chosen]}。','']
    lines+=['## 六个子项的去除消融','', '| 去除子项 | MAE变化（去除−完整） | 配对95%区间 |','|---|---:|---|']
    for key in COORD+RHYTHM:
        v=q['comparisons']['drop-'+key+' vs combined-unregularized']['communityMAE']
        lines.append(f'| {key} | {v["delta"]:+.6f} | [{v["ci95"][0]:+.6f}, {v["ci95"][1]:+.6f}] |')
    lines+=['', '负数表示去除后MAE更低。不能因为系数非负、归组后无零折，就把六个子项全数推荐保留。当前没有足够证据支持六子项完整方案替换P2；它们仅保留为研究消融，不生成部署模型。', '',
            'World Ender：P3 tail-visual 残差−0.3346，split-no-tail 为−0.3142，完整旧候选−0.3382，说明并非只靠撤回Arc惩罚就能解释旧版退步。本轮Arc单独修复、独立上段重罚和完整模型的残差均见 targets.csv；相关折已按采样边界修正重拟合。', '',
            '压缩效果也不能一概而论：base-burst-only 的 MAE最低（0.1988），base-tech-split为0.1996，base-visual-only为0.2026。Designant与Viyella仍获益，但Astral Quantization最终完整模型仍比P2更差（具体残差见标志谱表）；“不误伤”尚未满足。', '',
            'Breach：base-tech-split已到−0.4106，加入新Arc后退到−0.5187，新增协调未救回（−0.5243），完整为−0.5089。NULL完整退至−0.5813；Red and Blue and Green完整退至−1.3041。修复全库Arc跨度没有同时解决这些欠估，不能拿平均指标掩盖。','']
    lines+=['', '附：本轮机制负例促成了反拍基准及Arc采样边界修正，修正前结果完整保存在 p4-before-accent-neutrality；amendment.json声明修正原因。未含新版节奏及修复Arc的消融保持不变，其余重拟合，最终全部配对区间重新计算。', '']
    lines+=['## 验收建议','', '四档门槛结果：','', '```json',s.json.dumps(q['gates'],ensure_ascii=False,indent=2),'```','',
    '不建议替换 P2。软件对账、单调性和零泄漏检查只能确认实现与评估口径；新增轴还缺人工尺度锚点和独立有效性证据。若 MAE≤0.206 或四项显著改善、八轴支撑未满足，也不能用份额重分配、微弱正系数或最优扫描结果替代验收。六个 drop 消融均保留；没有稳定增量信号的子项不进入推荐部署方案，本轮不生成可发布候选。','',
    '复现：先运行 experiment.py extract，再运行 experiment.py fit、report.py、test_physical.py；均使用 src/arcaea/app/python.sh。完整协议、定义、尺度、节点、系数与训练/测试ID随折保存。验证命令及结果另见 verification.json。']
    (OUT/'REPORT.md').write_text('\n'.join(lines)+'\n')
if __name__=='__main__':main()
