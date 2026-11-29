"""Phase 0: diagnose existing P5 only; complete before B/C generation."""
from local_physics import *

SUSPECTS=['dropdead:beyond','viyellastears:future','gensounosatellite:eternal','astralquant:future','designant:future','medusa:future','lamentrain:future','aethercrest:future','superambulance:future']
SENTINELS=['arcahv:future','sacrosanct:future']
REGULAR=['tasogare:eternal','bookmaker:beyond','renegade:beyond','gengaozo:future','rekkaresonance:future']

def main():
    process('phase0');rows,_=setup();features=s.read(P5/'features.json');base=s.read(P5/'unregularized.json');ids=[q['id'] for q in rows]
    y=np.array([q['community'] if q['community'] is not None else q['official'] for q in rows]);res=np.array(base['pred'])-y
    cc=[i for i,q in enumerate(rows) if q['community'] is not None]
    neg=sorted(cc,key=lambda i:res[i])[:11]
    typical=sorted(cc,key=lambda i:features[ids[i]]['burst_same_finger'],reverse=True)[:4]
    highsv=sorted(range(len(rows)),key=lambda i:features[ids[i]]['visual_scroll']*features[ids[i]]['input_rate'],reverse=True)[:3]
    selected=list(dict.fromkeys(SUSPECTS+SENTINELS+REGULAR+[ids[i] for i in neg+typical+highsv]))
    audit={}
    for cid in selected:
        path=OUT/'phase0'/(cid.replace(':','--')+'.json')
        if path.exists():audit[cid]=s.read(path)
        else:guard();audit[cid]=extract(cid);s.write(path,audit[cid])
        # P5 pure aim has an action-tail scalar; derive a separate local curve
        # from the same actual transfers, rather than calling P2 aim P5 aim.
        if 'pureAimScalarCheck' not in audit[cid]:
            plan,source=s.plan_source(cid);d=f.canonical(plan,{o['id']:o['kind'] for o in source['objects']});events=[]
            for finger in {c['finger'] for c in d['contacts']}:
                contact_sequence=sorted([c for c in d['contacts'] if c['finger']==finger],key=lambda c:c['start'])
                for a,b in zip(contact_sequence,contact_sequence[1:]):
                    value=np.log2(1+np.linalg.norm((b['xy'][0]-a['xy'][-1])/1e9)/.5)/max(.035,(b['start']-a['end'])/1e6)
                    events.append((b['start'],float(value)))
            events.sort();tt=np.array([q[0] for q in events]);vv=np.array([q[1] for q in events]);old,_=frames(cid)
            scalar=round(f.tail(vv,np.ones(len(vv)),minimum=8),10);assert abs(scalar-features[cid]['aim_pure'])<1e-8
            lo=np.searchsorted(tt,old['ends']-500000,'right');hi=np.searchsorted(tt,old['ends'],'right');mass=np.r_[0,np.cumsum(vv)]
            curve=np.divide(mass[hi]-mass[lo],hi-lo,out=np.zeros(len(hi)),where=hi>lo)
            for w in (6,8,10,12):
                audit[cid]['peaks'][str(w)]['pureAimLocalMean']=peak(curve,old['seconds'],w)
                audit[cid]['peaks'][str(w)]['occupationTwo']=peak(old['x'][:,list(f.KEYS+f.VISUAL_KEYS).index('occupation_two')],old['seconds'],w)
            audit[cid]['pureAimScalarCheck']=scalar;s.write(path,audit[cid])
        print('PHASE0',cid,flush=True)
    records=[];sub=[];peakrows=[];oofsub=[]
    # Reconstruct existing fold subfeature contributions without any fitting.
    for seed in range(3):
        for fold in range(8):
            rec=s.read(P5/'cv/unregularized'/f'{seed}-{fold}.json');b=rec['model'];train=np.array([cid in rec['trainIds'] for cid in ids])
            ff,_,_=inputs(features,ids,train);testids=set(rec['testIds']);k=len(b['features'])
            for cid in selected:
                if cid not in testids:continue
                i=ids.index(cid);z=ind.design(ind.matrix([ff[i]],b['features']),b)[0];terms=z*np.array(b['parameters'])
                for j,key in enumerate(b['features']):
                    oofsub.append(dict(id=cid,seed=seed,fold=fold,feature=key,group=b['groupMapping'][key],raw=features[cid].get(key),
                      fittedInput=ff[i][key],trainingScale=b['scale'][j],trainingKnot=b['knots'][j],normalized=float(ind.normalized(ind.matrix([ff[i]],b['features']),b)[0,j]),
                      contribution=float(terms[j+1]+terms[j+k+1])))
    csvwrite('phase0_subfeature_oof.csv',oofsub)
    for cid in selected:
        i=ids.index(cid);q=rows[i];a=audit[cid]
        rec=dict(id=cid,chart=title(q),label=float(y[i]),labelSource='community' if q['community'] is not None else 'official',residual=float(res[i]))
        for g in GROUPS:rec[g+'Contribution']=base['contributions'][i][GROUPS.index(g)]
        peers=[j for j in cc if j!=i and abs(y[j]-y[i])<=.25]
        for j,g in enumerate(GROUPS):rec[g+'PeerDelta']=float(base['contributions'][i][j]-np.median(np.array(base['contributions'])[peers,j])) if peers else None
        for k in ['burst_same_finger','endurance','aim_pure','input_rate','occupation_two','tech_side','tech_crowd','tech_event','visual_scroll','visual_occlusion']:
            rec[k]=features[cid][k];rec[k+'Percentile']=float(np.mean([features[c][k]<=features[cid][k] for c in ids]))
        for kind,values in a['subfeatures']['visual'].items():
            sub.append(dict(id=cid,feature=kind,**values))
        facts=s.read(s.VISUAL/(cid.replace(':','--')+'-aff-reading.json.gz'))
        notes=facts['reading']['visual']['perNote']
        for key in ('svError','visibleMs','occludedFraction','clearLeadMs'):
            values=np.array([q[key] for q in notes]);sub.append(dict(id=cid,feature=key,mean=float(values.mean()),p50=float(np.quantile(values,.5)),p90=float(np.quantile(values,.9)),p99=float(np.quantile(values,.99)),maximum=float(values.max()),activeFraction=float(np.mean(values>0))))
        records.append(rec)
        for width,pv in a['peaks'].items():
            for key,value in pv.items():peakrows.append(dict(id=cid,windowSeconds=int(width),measure=key,**value))
    csvwrite('phase0_charts.csv',records);csvwrite('phase0_event_distributions.csv',sub);csvwrite('phase0_local_peaks.csv',peakrows)
    regular=[]
    for cid in REGULAR:
        a=audit[cid]['regularity'];i=ids.index(cid)
        regular.append(dict(id=cid,residual=float(res[i]),**{'displacementLag'+str(l):a['displacementLag'][str(l)] for l in (1,2,4)},
          **{'xLag'+str(l):a['displacementXLag'][str(l)] for l in (1,2,4)},speedVariance=a['speedVariance'],intervalVariance=a['intervalVariance'],
          alternationFraction=a['alternationFraction'],peak6s=audit[cid]['peaks']['6']['actionDensity']['value'],peak10s=audit[cid]['peaks']['10']['actionDensity']['value'],
          **{g:base['contributions'][i][GROUPS.index(g)] for g in RADAR},
          **{g+'PeerDelta':next(q for q in records if q['id']==cid)[g+'PeerDelta'] for g in RADAR}))
    csvwrite('phase0_regularity.csv',regular)
    # Quantify spread and lack of reliance on one event: delete largest rapid event
    # from its precise trailing2s windows and re-pool. No model is changed.
    a=audit['designant:future'];old,_=frames('designant:future');curve=old['x'][:,list(f.KEYS+f.VISUAL_KEYS).index('burst_same_finger')]
    maximum=a['rapidTop'][0];mask=(old['ends']/1e6>=maximum['timeSeconds'])&(old['ends']/1e6<maximum['timeSeconds']+2)
    removed=f.tail(np.maximum(0,curve-mask*maximum['value']/2),old['seconds'])
    raw=features['designant:future']['burst_same_finger'];times=np.array([q['timeSeconds'] for q in a['rapidEvents']]);values=np.array([q['value'] for q in a['rapidEvents']])
    spread=[dict(startSeconds=t,endSeconds=t+10,count=int(np.sum((times>=t)&(times<t+10))),mass=float(values[(times>=t)&(times<t+10)].sum())) for t in np.arange(0,a['durationSeconds'],10)]
    csvwrite('phase0_designant_segments.csv',spread)
    burstproof=dict(rawTotal=raw,p5InputSqrt=float(np.sqrt(raw)),rapidCount=a['rapidCount'],maxSingleEvent=maximum,removeLargestEventRaw=removed,removeLargestRelativeChange=float((removed-raw)/raw),
      rawPercentile=float(np.mean([features[c]['burst_same_finger']<=raw for c in ids])),episodes10s=spread)
    windows=[dict(axis='burst',source='runs/p2-xray-joint/features.py:211-221; P5 inputs',window='2s trailing / .25s steps',pool='top20% time, minimum4s; then sqrt',primitive='sum(max(0,.13/same-finger-IOI - 1))/2; IOI<=2ms omitted'),
      dict(axis='endurance',source='runs/p2-xray-joint/features.py:136-147,243',window='forcing uses2s action rate; load tau30s/recovery4s; last3s cold baseline',pool='max-hand historical excess*forcing; top20% time/min4s',primitive='starts/8 + hand occupancy/2 + Arc load/4'),
      dict(axis='aim',source='research/ten-domain-rebuild/features.py:92-97,169',window='release-to-next-start, floor35ms',pool='top20% actions, minimum8 actions',primitive='log2(1+distance/.5)/availableSeconds; not frame time-tail'),
      dict(axis='density',source='runs/p2-xray-joint/features.py:201-206',window='input_rate trailing2s, occupancy exact .25s integral',pool='each top20% time/min4s',primitive='effective actual downs /2 and min(fingers,2)')]
    csvwrite('phase0_windows.csv',windows)
    # Existing tails have no consecutive-duration constraint. Diagnose that fact;
    # proposed fixed-window climax feature is a conditional prototype, not proof.
    conditions=dict(C1fix=False,C1fixReason='No isolated singularity or authored-SV/fake-note term in burst. 190 effective same-finger short intervals; bounded maximum1.281. Fixing B hand assignment is forbidden this round.',
      C1climax=True,C1climaxReason='Current top20% time/action tails do not preserve contiguous5–15s concentration; endurance subtracts fresh3s then pools whole-song upper20%. Prototype only: full8/10/12s peak of .5s effective action rate, one subfeature within burst.',
      missingSentinels=['Ember'],sentinelPolicy='Absent from frozen610; unavailable, no heldout access or fabricated residual.',highDensitySVControls=[ids[i] for i in highsv])
    result=dict(method='p6-phase0/1',charts=records,designant=burstproof,negative11=[ids[i] for i in neg],typicalBurst=[ids[i] for i in typical],
      visualSuspects=SUSPECTS,visualSentinels=SENTINELS,regularity=regular,windows=windows,conditions=conditions,
      rankPolicy='Whole frozen610 empirical percentiles are descriptive forensic output ONLY; never passed to model/gates/knots/scales.')
    write('phase0_forensic_audit.json',result)
    by={q['id']:q for q in records}
    lines=['# P6 Phase 0：P5 只读取证','','仅分析冻结610谱、P5既有特征/24折OOF和其既有B执行/视觉缓存；未拟合或改写模型。原始分位排名仅供诊断，不进入后续训练。残差=OOF预测−点标签。每张谱的事件、极值时间、6/8/10/12s峰值均见 phase0/*.json 和CSV。',
      '', '## 1. Designant. FTR 爆发异常','','代码直接原因是短同指输入间隔超额累计，而非玩家所说的连续高密爆发分类。源码不读取SV、伪音符、名义双押数；读取实际执行的去重(finger,time)输入。手序是否造成不必要同指连打属于B主轨迹问题，本轮不改。',
      f'原始爆发={raw:.10f}，P5输入sqrt={np.sqrt(raw):.6f}，610谱经验分位={burstproof["rawPercentile"]:.2%}。190次正超额事件；最大单次={maximum["value"]:.6f}（IOI={maximum["ioiMs"]:.3f}ms，t={maximum["timeSeconds"]:.6f}s）。去掉最大事件后原始值={removed:.6f}，变化={(removed-raw)/raw:.2%}。不能将它解释为单个极短尖点，更没有证据支持本轮C1-fix。',
      'P5的归一化是log1p/训练正值q90，不是经验CDF；节点来自训练q75。诊断分位高不等于分位数变换制造异常。下表贡献是绝对加分；题述+0.338是邻域差值，二者不同。全部子特征逐测试折的原值/拟合输入/训练尺度/节点/归一化/贡献见phase0_subfeature_oof.csv；视觉投影原语SV、可见时长、遮挡、clearLead分布见事件CSV。','']
    lines+=table(['谱面','残差','原始爆发','爆发贡献','正超额数','10s峰值动作/s'],[[title(rows[ids.index(cid)]),f'{by[cid]["residual"]:+.6f}',f'{by[cid]["burst_same_finger"]:.6f}',f'{by[cid]["burstContribution"]:.6f}',audit[cid]['rapidCount'],f'{audit[cid]["peaks"]["10"]["actionDensity"]["value"]:.3f}'] for cid in list(dict.fromkeys(['designant:future']+[ids[i] for i in typical]+[ids[i] for i in neg[:4]]))])
    lines+=['','## 2. 四轴窗口与11张负残差谱','']+table(['轴','窗口','聚合','原语'],[[q['axis'],q['window'],q['pool'],q['primitive']] for q in windows])
    lines+=['','定位P5标量按动作尾部聚合；pureAimLocalMean峰值从同一批实际接触位移重建.5s事件均值，再取连续窗口峰值，逐谱核对动作尾部标量等于冻结aim_pure。旧缓存aim列仍保留，带P2交叉倍率，不混称P5纯定位。密度两项均给连续峰值：真实动作中心.5s率及精确occupationTwo；峰值载荷表见phase0_local_peaks.csv。','']
    lines+=table(['谱面','残差','爆发/耐力/定位/密度OOF贡献','四项原始分位（爆/耐/纯定/率）','6s/10s/12s峰值动作/s'],[[title(rows[i]),f'{res[i]:+.6f}',' / '.join(f'{by[ids[i]][g+"Contribution"]:.3f}' for g in ('burst','endurance','aim','density')),' / '.join(f'{by[ids[i]][k+"Percentile"]:.1%}' for k in ('burst_same_finger','endurance','aim_pure','input_rate')),' / '.join(f'{audit[ids[i]]["peaks"][w]["actionDensity"]["value"]:.2f}' for w in ('6','10','12'))] for i in neg])
    lines+=['','现有聚合保留最高若干离散片段，未编码它们是否连续；存在连续时长信息缺口，但这不是“新增高潮项必然有效”的证据。按预定8/10/12s三种固定时长，进入独立C-climax原型验证；C1-fix跳过。','', '## 3. 视觉/技巧正负对照','','Ember未匹配冻结610谱，标记缺失。Sacrosanct准确ID=sacrosanct:future；Arcahv和Sacrosanct均仅官方点标签，没有社区残差。额外高密SV对照按冻结原始视觉×输入率选出，仅诊断，不能替代Ember。事件分布完整见 phase0_event_distributions.csv。','']
    lines+=table(['谱面','残差','视觉OOF','技巧OOF','scroll/occlusion原始','side/crowd/event原始','事件操作率P50/P90/P99'],[[title(rows[ids.index(cid)]),f'{by[cid]["residual"]:+.4f}',f'{by[cid]["visualContribution"]:.4f}',f'{by[cid]["techniqueContribution"]:.4f}',' / '.join(f'{features[cid][k]:.4f}' for k in ('visual_scroll','visual_occlusion')),' / '.join(f'{features[cid][k]:.4f}' for k in ('tech_side','tech_crowd','tech_event')),' / '.join(f'{audit[cid]["subfeatures"]["visual"]["localActionRate"][k]:.2f}' for k in ('p50','p90','p99'))] for cid in list(dict.fromkeys(SUSPECTS+SENTINELS+[ids[i] for i in highsv]))])
    lines+=['','原视觉以2s窗内每个视觉事件的均值取时间上尾，不含操作率；技巧side/crowd按时间上尾、event按动作上尾，均未区分局部操作紧迫度。B轨将检验这一明确的定义缺口；不能仅凭疑似组标题认定其值虚高。','', '## 4. 规整/重复度矛盾组（仅诊断）','','位移序列按手指分别构造相邻接触位移后串接，lag只在每指内部计算（见下方修正后的CSV定义）；速度使用释放到下一接触可用时间，35ms下限；动作间隔方差单位s²。左右手交替只看单手动作时刻，排除同步双押。周期性另给局部操作率1/2/4s自相关。二维执行几何不能识别解剖学反手或不可避免性，不入模。','']
    lines+=table(['谱面','残差','位移lag1/2/4','速度方差','间隔方差','交替比例','6s/10s峰值'],[[title(rows[ids.index(q['id'])]),f'{q["residual"]:+.4f}',' / '.join('未定义' if q['displacementLag'+str(l)] is None else f'{q["displacementLag"+str(l)]:.3f}' for l in (1,2,4)),f'{q["speedVariance"]:.3f}',f'{q["intervalVariance"]:.5f}',f'{q["alternationFraction"]:.3f}',f'{q["peak6s"]:.2f} / {q["peak10s"]:.2f}'] for q in regular])
    lines+=['','这些统计不形成单调统一解释；正负残差并非由一个规整度数值分开。各轴绝对OOF贡献与同定数±0.25邻域差见机器表；不能把轴加分称为轴的因果残差。后续P6.5/P7若研究周期性，应先定义不依赖曲名的机制与控制组。']
    (OUT/'phase0_forensic_audit.md').write_text('\n'.join(lines)+'\n')
    print('PHASE0 COMPLETE',conditions,flush=True)

if __name__=='__main__':main()
