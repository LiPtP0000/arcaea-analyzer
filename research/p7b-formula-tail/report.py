"""Paired 3000-family bootstrap and complete diagnostic report, fixed OOF predictions."""
from engine import *
from scipy.stats import rankdata
import csv
METRICS=['communityMAE','communityRMSE','communitySpearman','highBias','testifyResidual','extremeCount','p90','p95','fullRange','mainRange','mainP99P01','officialMAE','officialRMSE']
def csvwrite(name,rows):
 with (OUT/name).open('w') as fp:
  w=csv.DictWriter(fp,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def calc(p,y,key):
 e=p-y
 if key.endswith('MAE'):return abs(e).mean(1)
 if key.endswith('RMSE'):return np.sqrt((e*e).mean(1))
 if key in ('highBias','testifyResidual'):return e.mean(1)
 if key=='extremeCount':return (abs(e)>.43).sum(1)
 if key in ('p90','p95'):return np.quantile(abs(e),.9 if key=='p90' else .95,axis=1)
 if key in ('fullRange','mainRange'):return np.ptp(e,axis=1)
 if key=='mainP99P01':return np.quantile(e,.99,axis=1)-np.quantile(e,.01,axis=1)
 a=rankdata(p,axis=1);a-=a.mean(1)[:,None];b=rankdata(y);b-=b.mean();return a@b/np.maximum(1e-15,np.linalg.norm(a,axis=1)*np.linalg.norm(b))
def bundles():
 bb={**{n:s.read(OLD/(n+'.json')) for n in ('P2','P5','B2-rate')},**{p.stem:s.read(p) for p in sorted(OUT.glob('*.json')) if p.stem in SPECS or p.stem.startswith('S-')}}
 rows,_=setup()
 for n in ('P2','P5','B2-rate'):
  paths=sorted((r.p2.BASE/'cv/P2').glob('*.json')) if n=='P2' else sorted((ROOT/'runs/p5-pruned-candidate/cv/unregularized' if n=='P5' else OLD/'cv/B2-rate').glob('*.json'));models=[s.read(p)['model'] for p in paths];bb[n]['nominalParameters']=len(models[0]['parameters']);dims=[]
  from scipy.linalg import null_space
  from common import p5
  raw=s.read(ROOT/'runs/p5-pruned-candidate/features.json');ids=[q['id'] for q in rows]
  for path,m in zip(paths,models):
   rec=s.read(path);train=np.array([cid in set(rec['trainIds']) for cid in ids]);rr=[q for q,t in zip(rows,train) if t]
   if n=='P2':ff=[raw[cid] for cid in ids]
   elif n=='P5':ff,_,_=p5.inputs(raw,ids,train,'unregularized')
   else:_,_,basis,_,_=load_fold(rows,*map(int,path.stem.split('-')),dict(family='pwl'));ff=None
   z=basis['z'][train] if n=='B2-rate' else ind.design(ind.matrix(ff,m['features']),m)[train];p=np.array(m['parameters']);free=np.r_[True,p[1:]>1e-7];pred=z@p;active=[]
   for band in m['endpointConstraints']:
    mask=np.array([(q['community'] is None and q['official']<8) if band['label']=='official-7' else (q['community'] is None and 8<=q['official']<9) if band['label']=='official-8' else (q['community'] is not None and q['community']>=11) for q in rr]);v=pred[mask].mean()
    if min(v-band['lowerPredictionBound'],band['upperPredictionBound']-v)<1e-7:active.append(z[mask].mean(0)[free])
   null=null_space(np.array(active)) if active else np.eye(int(free.sum()));dims.append(int(np.linalg.matrix_rank(z[:,free]@null,tol=1e-7)) if null.shape[1] else 0)
  bb[n]['effectiveParameters']=float(np.mean(dims))
 if (OUT/'audit.json').exists():
  audit=s.read(OUT/'audit.json')
  for n in bb:
   dims=[q['effectiveDegreesOfFreedom'] for q in audit['records'] if q['candidate']==n]
   if dims:bb[n]['effectiveParameters']=float(np.mean(dims))
 return bb
def bootstrap(rows,bb):
 names=list(bb);p=np.array([bb[n]['pred'] for n in names]);c=np.array([q['community'] is not None for q in rows]);y=np.array([q['community'] if q['community'] is not None else q['official'] for q in rows]);groups=np.array([q['group'] for q in rows]);result={n:{} for n in names}
 for key in METRICS:
  mask=~c if key.startswith('official') else c&(y>=11) if key=='highBias' else c&np.array([q['id']=='testify:beyond' for q in rows]) if key=='testifyResidual' else c&np.array([q['song']!='redandblueandgreen' and 'red and blue and green' not in q['title'].lower() for q in rows]) if key.startswith('main') else c
  ix=np.flatnonzero(mask);assert len(ix)>0,key
  blocks=[ix[groups[ix]==g] for g in sorted(set(groups[ix]))];rng=np.random.default_rng(931);point=calc(p[:,ix],y[ix],key);draws=np.empty((3000,len(names)))
  for j in range(3000):
   ii=np.concatenate([blocks[k] for k in rng.integers(len(blocks),size=len(blocks))]);draws[j]=calc(p[:,ii],y[ii],key)
  for j,n in enumerate(names):
   q=dict(value=float(point[j]),ci95=np.quantile(draws[:,j],[.025,.975]).tolist(),n=len(ix))
   for ref in ('B2-rate','P5'):
    k=names.index(ref);q['vs'+ref]=dict(delta=float(point[j]-point[k]),ci95=np.quantile(draws[:,j]-draws[:,k],[.025,.975]).tolist())
   result[n][key]=q
  print('BOOT',key,len(names),flush=True)
 return result

def health(b):
 support=b['foldSupport'];span=np.mean([q['span'] for q in support],axis=0)
 return dict(axisZeroFolds={g:int(sum(q['zeroSpan'][j] for q in support)) for j,g in enumerate(GROUPS) if j>=2},bonusConstantFolds=int(sum(q['effectiveZero'][1] for q in support)),densitySpanShare=float(span[0]/sum(span)),radarSpanShares={g:float(span[j]/sum(span[2:])) for j,g in enumerate(GROUPS) if j>=2},effectiveParameters=b.get('effectiveParameters'),nominalParameters=b.get('nominalParameters'))
def admit(n,m,h):
 d={k:v['vsB2-rate'] for k,v in m.items()};fire=all(d[k]['ci95'][0]<=0 and d[k]['delta']<=.0005 for k in ('officialMAE','officialRMSE'));struct=not any(h['axisZeroFolds'].values()) and h['bonusConstantFolds']==0;accuracy=all(d[k]['delta']<=.001 for k in ('communityMAE','communityRMSE'))
 gain=any(d[k]['ci95'][1]<0 for k in ('communityMAE','communityRMSE','mainRange','mainP99P01')) or (n.startswith('F') and n!='F3-B2' and accuracy) or (abs(m['highBias']['value'])+.01<=abs(m['highBias']['value']-d['highBias']['delta']) and (d['highBias']['ci95'][0]>0 or d['highBias']['ci95'][1]<0)) or (abs(m['testifyResidual']['value'])+.01<=abs(m['testifyResidual']['value']-d['testifyResidual']['delta']))
 return dict(accepted=bool(fire and struct and accuracy and gain),officialFirewall=fire,structuralHealthy=struct,communityWithin001=accuracy,coreGain=bool(gain))
def table(headers,data):return '\n'.join(['| '+' | '.join(headers)+' |','|'+'|'.join(['---']*len(headers))+'|']+['| '+' | '.join(str(x) for x in row)+' |' for row in data])
def main():
 rows,_=setup();missing=[n for n in SPECS if not (OUT/(n+'.json')).exists()];assert not missing, f'Incomplete single-track suite: {missing}';bb=bundles();mm=bootstrap(rows,bb);hh={n:health(b) for n,b in bb.items()};aa={n:admit(n,mm[n],hh[n]) for n in bb if n not in ('P2','P5','B2-rate')};write(OUT/'metrics.json',dict(draws=3000,unit='song/version family',seed=931,metrics=mm,health=hh,admission=aa));write(OUT/'admission.json',aa)
 panels=[]
 for n,b in bb.items():
  row=dict(variant=n)
  for k in METRICS:
   row[k]=mm[n][k]['value']
   for ref in ('B2-rate','P5'):
    item=mm[n][k]['vs'+ref];row[k+'_delta_vs_'+ref]=item['delta'];row[k+'_CI95_vs_'+ref]=json.dumps(item['ci95'])
  row.update({k:json.dumps(v) if isinstance(v,dict) else v for k,v in hh[n].items()});panels.append(row)
 csvwrite('main-panel.csv',panels)
 fs=[n for n in bb if n.startswith('F') and bb[n].get('spec',{}).get('family')!='pwl'];bestf=min(fs,key=lambda n:mm[n]['communityRMSE']['value']);accepted=[n for n,v in aa.items() if v['accepted']];best=min(['B2-rate']+accepted,key=lambda n:mm[n]['communityRMSE']['value']);bestoverall=min(bb,key=lambda n:mm[n]['communityRMSE']['value'])
 recs=[s.read(p) for p in sorted((OUT/'cv'/bestf).glob('*.json'))];params=np.array([q['parameters'] for q in recs]);mean=params.mean(0);std=params.std(0,ddof=1);summary=dict(bestAnalytic=bestf,selection='minimum exploratory community RMSE among Track F',referenceConstants=dict(zip(KEYS,REF.tolist())),units=dict(zip(KEYS,UNITS)),mean=mean.tolist(),sd=std.tolist(),cv=np.divide(std,abs(mean),out=np.zeros_like(std),where=abs(mean)>1e-10).tolist(),cvDefined=(abs(mean)>1e-10).tolist(),foldParameters=params.tolist(),formula='C0 + sum_j w_j psi(x_j/x_j0; beta_j)' + (' + gamma softplus(y-10.5)^2' if bb[bestf]['spec'].get('tail') else ''),spec=bb[bestf]['spec']);write(OUT/'formula-summary.json',summary)
 for name in fs:
  rp=[s.read(p) for p in sorted((OUT/'cv'/name).glob('*.json'))];pv=np.array([q['parameters'] for q in rp]);pm=pv.mean(0);ps=pv.std(0,ddof=1)
  summary.setdefault('allAnalyticParameters',{})[name]=dict(mean=pm.tolist(),sd=ps.tolist(),cv=np.divide(ps,abs(pm),out=np.zeros_like(ps),where=abs(pm)>1e-10).tolist(),folds=pv.tolist(),maxObjectiveSpread=max(q['objectiveSpread'] for q in rp))
 write(OUT/'formula-summary.json',summary)
 # Complete numeric formula, directly pasteable without symbolic coefficients.
 terms=[]
 for j,key in enumerate(KEYS):
  shape=0 if key in ('input_rate','occupation_two','burst_same_finger','endurance','aim_pure') else 1
  beta=mean[15+shape] if bb[bestf]['spec']['family']=='shared' else mean[15+j]
  if bb[bestf]['spec']['family']=='box':term=f"{mean[1+j]:.8f}*((1+{key}/{REF[j]})^({beta:.8f})-1)/({beta:.8f})" if abs(beta)>1e-4 else f"{mean[1+j]:.8f}*ln(1+{key}/{REF[j]})"
  else:term=f"{mean[1+j]:.8f}*(({key}/{REF[j]}+0.0001)^({beta:.8f})-0.0001^({beta:.8f}))"
  terms.append(term)
 summary['numericFormula']=f"y0={mean[0]:.8f}+"+'+'.join(terms)
 if bb[bestf]['spec'].get('tail'):summary['numericFormula']+=f"; y=y0+{mean[-1]:.8f}*softplus(y0-10.5)^2"
 write(OUT/'formula-summary.json',summary)
 # Fixed raw-load probes, no test-label or corpus quantiles.
 extrap=[]
 for j,key in enumerate(KEYS):
  shape=0 if key in ('input_rate','occupation_two','burst_same_finger','endurance','aim_pure') else 1
  for multiplier in (0.,1.,2.,4.):
   contributions=[];pwl=[]
   for seed in range(3):
    for fold in range(8):
     old=s.read(OLD/'cv/B2-rate'/f'{seed}-{fold}.json')['model'];rr=s.read(OUT/'cv'/bestf/f'{seed}-{fold}.json');p=np.array(rr['parameters']);b=dict(u=np.zeros((1,14)),groups=list(range(10))+[0]*4,nshape=2 if bb[bestf]['spec']['family']=='shared' else 14,shapeidx=np.array([0 if k in ('input_rate','occupation_two','burst_same_finger','endurance','aim_pure') else 1 for k in KEYS]) if bb[bestf]['spec']['family']=='shared' else np.arange(14));b['u'][0,j]=multiplier
     v=forward(p,b,bb[bestf]['spec'])[0][0]-p[0];contributions.append(float(v))
     norm=np.log1p(multiplier*REF[j])/np.log1p(old['scale'][j]);hinge=max(0.,norm-old['knots'][j]);pwl.append((min(norm,old['knots'][j])+.2*hinge)*old['parameters'][1+j]+hinge*old['parameters'][15+j])
   extrap.append(dict(feature=key,rawLoad=multiplier*REF[j],referenceMultiple=multiplier,analyticContributionMean=float(np.mean(contributions)),B2PWLContributionMean=float(np.mean(pwl))))
 csvwrite('formula-extrapolation.csv',extrap)

 y=np.array([q['community'] if q['community'] is not None else q['official'] for q in rows]);c=np.array([q['community'] is not None for q in rows]);base=np.array(bb['B2-rate']['pred']);bp=np.array(bb[best]['pred']);ext=[]
 for i,q in enumerate(rows):
  selected=(c[i] and abs(base[i]-y[i])>.43) or q['song'] in ('testify','pentiment','lamentrain','viciousheroism','genocider') or any(x in q['title'].lower() for x in ('testify','pentiment','lament rain','vicious heroism','genocider'))
  if selected:ext.append(dict(id=q['id'],title=q['title'],community=q['community'],official=q['official'],baselinePrediction=base[i],baselineResidual=base[i]-y[i],best=best,bestPrediction=bp[i],bestResidual=bp[i]-y[i],analytic=bestf,analyticResidual=bb[bestf]['pred'][i]-y[i]))
 csvwrite('extremes-comparison.csv',ext)
 phy=[s.read(OUT/'physical'/(q['id'].replace(':','--')+'.json')) for q in rows];multi=[]
 for i,q in enumerate(rows):
  item=dict(id=q['id'],title=q['title'],**{k:phy[i][k] for k in ('maxFingers','power','excessFingerSeconds')})
  for name in ('B2-rate','M1a','M1b'):
   if name in bb:item[name+'_bonus']=bb[name]['contributions'][i][1];item[name+'_residual']=bb[name]['pred'][i]-y[i]
  multi.append(item)
 csvwrite('multifinger-all.csv',multi);top=sorted([x for x in multi if x['maxFingers']>2],key=lambda q:q['power'],reverse=True)[:15];csvwrite('multifinger-top15.csv',top)
 for x in multi:
  if x['maxFingers']<=2:assert x['power']==0 and all(x.get(n+'_bonus',0)==0 for n in ('M1a','M1b'))
 def value(n,k):return f'{mm[n][k]["value"]:.6f}'
 lines=['# P7B：解析公式、超双指与尾敏回归','',f'严格准入后推荐：**{best}**。全候选最低社区 RMSE：{bestoverall}；解析族最低社区 RMSE：{bestf}。这些是同一冻结开发集上的探索结果，尚无独立确认集，不能据此宣布模型有效或全面胜出。','',
 '结论：本轮没有解析候选同时守住B2-rate的社区精度，因此没有候选在“公式化、极差、Testify/≥11 Bias、泛化精度”四方面全面超越B2-rate。', '', '## 数据、损失与推断边界','',
 '冻结610谱，156社区、454仅官方，3 seeds × 8家族隔离折。沿用P6逐折训练/测试ID、端点均值约束与官方7.x区间[7,8]训练损失；评估使用点标签。单线程、逐折独立Python进程，折JSON原子保存，失败即停。原始数据与既有缓存只读；所有新增脚本和产物限于P7B两个目录。',
 '解析模型固定参考尺度，不读train_q75/train_q90；缺值回填训练折中位数。F族取消instant q95门槛，直接使用原始bonus_event；因而F与B2差异包含公式及多指门槛，M轨单独给出多指对照。PWL候选沿用训练折预处理。LDS只用社区训练标签计算Gaussian KDE（含自身核），社区权重均值归一为1，官方权重保持.05。T2保留同一端点约束；q损失在残差.3附近对齐平方损失尺度。',
 '全部CI来自3000次固定OOF预测的配对歌曲/版本家族bootstrap（seed931），分别相对B2-rate与P5；不重拟合、不校正多候选选择。Testify只有一个歌曲组，区间退化，不能解释成统计显著。highBias以有符号残差展示，改善须看离0距离。极差统一指残差Max−Min；main仅剔除RBG BYD，不替代全集指标。有效自由参数量=训练预测Jacobian在活动边界/均值约束切空间上的秩（24折均值）；所有候选与历史参照采用相同口径；完整24折参数见JSON。',
 '## 全实验主面板','',table(['候选','MAE','RMSE','ρ','≥11 Bias','Testify','extreme','P90','P95','全集极差','主极差','主P99−P01','官方MAE','官方RMSE','参数有效/名义'],[[n]+[value(n,k) for k in METRICS]+[f'{hh[n]["effectiveParameters"]}/{hh[n]["nominalParameters"]}'] for n in bb]),'',
 '所有数值的绝对CI与相对双基线CI见metrics.json，平面展开见main-panel.csv。','',table(['候选','ΔMAE [95%CI]','ΔRMSE [95%CI]','Δ官方MAE [95%CI]','Δ官方RMSE [95%CI]'],[[n]+[f'{mm[n][k]["vsB2-rate"]["delta"]:+.6f} {mm[n][k]["vsB2-rate"]["ci95"]}' for k in ('communityMAE','communityRMSE','officialMAE','officialRMSE')] for n in bb]),'',
 '## 结构与准入','',table(['候选','八轴有效零折/24','多指常数折/24','密度跨度份额','雷达内部跨度占比','准入'],[[n,str(hh[n]['axisZeroFolds']),hh[n]['bonusConstantFolds'],f'{hh[n]["densitySpanShare"]:.4f}',str(hh[n]['radarSpanShares']),str(aa.get(n,'参照'))] for n in bb]),'',
 '准入在组合前执行：官方两个指标点差≤.0005且CI下界≤0；社区MAE/RMSE点差均≤.001；八轴有效零折与多指常数折均为0。核心进展为显著误差/主极差收益、解析化且精度代价≤.001、高端绝对偏差改善至少.01且差值CI排除0或Testify绝对残差下降至少.01。门槛容差不等于已证明无退步；.01的单谱/偏差实质改善阈值在看到初步单项结果后写入，仅用于探索组合筛选，不属于事前注册的确认检验。','',
 '## Track S组合', '', ('无跨轨组合：没有至少两条轨道同时满足准入；未运行未获准组合，不填造组合指标。' if not any(n.startswith('S-') for n in bb) else str(s.read(OUT/'combination-protocol.json'))), '', '## 闭式物理公式展示卡','',f'解析族选中 {bestf}。公式是24折参数均值的可读展示；OOF指标来自逐折模型，不来自这个均值模型。CV在均值接近0时未定义；JSON的cvDefined标记其有效性，无效位置的0仅为占位。','',
 '$$\\hat y='+f'{mean[0]:.8f}'+r'+\sum_{j=1}^{14} w_j\,\psi(x_j/x_{j,0};\beta_j)'+(' + \\gamma\\,\\operatorname{softplus}(\\hat y_0-10.5)^2' if bb[bestf]['spec'].get('tail') else '')+'$$','',
 ('其中 $\\psi(u;\\beta)=((1+u)^\\beta-1)/\\beta$，$\\beta=0$取$\\ln(1+u)$。' if bb[bestf]['spec']['family']=='box' else '其中 $\\psi(u;\\beta)=(u+10^{-4})^\\beta-(10^{-4})^\\beta$。'),'',
 table(['j / 输入','物理单位或定义','固定x0','w均值±SD','w CV','β均值±SD','β CV'],[[f'{j+1} {k}',UNITS[j],REF[j],f'{mean[1+j]:.8f} ± {std[1+j]:.8f}',(f'{summary["cv"][1+j]:.4f}' if summary['cvDefined'][1+j] else '未定义'),f'{mean[15+(0 if k in ("input_rate","occupation_two","burst_same_finger","endurance","aim_pure") else 1) if bb[bestf]["spec"]["family"]=="shared" else 15+j]:.8f} ± {std[15+(0 if k in ("input_rate","occupation_two","burst_same_finger","endurance","aim_pure") else 1) if bb[bestf]["spec"]["family"]=="shared" else 15+j]:.8f}',f'{summary["cv"][15+(0 if k in ("input_rate","occupation_two","burst_same_finger","endurance","aim_pure") else 1) if bb[bestf]["spec"]["family"]=="shared" else 15+j]:.4f}'] for j,k in enumerate(KEYS)]),'',
 f'截距SD={std[0]:.8f}。尾曲率（若有）均值/SD={mean[-1]:.8f}/{std[-1]:.8f}。各族24折系数、SD、CV见formula-summary.json；各项在0、1、2、4倍固定参考负荷下与B2 PWL的贡献对照见formula-extrapolation.csv（多指原始门槛与变换口径另列，非精度因果拆解）。各输入保持原P5/P6物理定义，参考值是预设整数/半整数，不是分位数。occupation_two接近常数时与截距不可辨识；有效参数计数不能消除这个问题。解析族可外推，但β>1并不保证Testify纠偏；请以逐谱OOF表为准。',
 '完整数值闭式（输入列名与上表一致）：', '', '`'+summary['numericFormula']+'`', '', '## 极端谱对照','',table(['谱','标签','B2残差',best+'残差',bestf+'残差'],[[q['id'],q['community'] if q['community'] is not None else q['official'],f'{q["baselineResidual"]:+.6f}',f'{q["bestResidual"]:+.6f}',f'{q["analyticResidual"]:+.6f}'] for q in ext]),'',
 '## 超双指专项','',
 '从冻结B实际接触轨迹逐指合并占用区间，精确扫描并发边界；零长按下赋2ms物理同时性容差。e=max(0,f−2)，乘±.25s有效按下速率；时间上尾1%且最少1秒，无2指截断、无输出加分上限。M1a替换旧bonus为log1p(power/8)，M1b另加log1p(raw instant)，非负系数自由拟合。项只进入bonus，不进入8轴。',
 f'冻结范围内纯双指谱共{sum(x["maxFingers"]<=2 for x in multi)}张，M1a/M1b误触发率0%；完整逐谱贡献见multifinger-all.csv。此处全库指冻结610，不读取冻结范围外谱。', '',table(['谱','最大并发指','功率','M1a贡献','M1b贡献'],[[x['id'],x['maxFingers'],f'{x["power"]:.6f}',x.get('M1a_bonus'),x.get('M1b_bonus')] for x in top]),'',
 '## 验证与客观建议','',
 f'审计状态：{s.read(OUT/"audit.json")["passed"] if (OUT/"audit.json").exists() else "待完成"}。独立数值梯度/KKT、家族隔离、预处理重算、OOF与贡献对账见audit.json。软件检查见verification.json。若存在失败或局部最优初值分歧，必须作为限制保留，不能由低误差掩盖。',
 f'严格准入候选：{accepted}。最终推荐保留{best}作为离线评审对象；没有据此自动更新active.json。解析化、极差、高端偏差和总体精度的全面超越，必须逐项检查CI与结构条件；本研究未提供独立确认集，不作全面超越声明。']
 (OUT/'P7B_REPORT.md').write_text('\n'.join(lines)+'\n')
 print('REPORT',best,bestf,accepted,flush=True)
if __name__=='__main__':main()
