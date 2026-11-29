"""Read-only post-lock reporting; never selects or refits a model."""
from common import *
from paired_bootstrap import bootstrap
import model_runtime as runtime
from evaluate import transform
from arcaea.model import independent as ind
from arcaea.model.input_transform import transform_raw

def fmt(d):return f"{d['delta']:+.6f} [{d['ci95'][0]:+.6f}, {d['ci95'][1]:+.6f}]"
def rng(d):return '/'.join(f'{d[k]:.3f}' for k in ('min','median','max'))

def predictions(name,ids):
    m=read(OUT/f'evaluation/{name}/model.json');raw=read(OUT/f'raw/{name}.json.gz')
    if m['format']=='p9-potential-model/1':return runtime.forward(raw,ids,m)['predictions']
    ff,_=transform(raw,ids,state=m['inputPreprocess']['state']);return ind.predict(ff,m)

def main():
    lock=read(OUT/'FINAL_FROZEN.json');decision=read(OUT/'decision.json');selected=lock['selected'];names=decision['variants'];rows=read(OUT/'phase0_baseline/rows.json');allrows=read(OUT/'dataset-728.json');allids=[r['id'] for r in allrows];ids=[r['id'] for r in rows];testids=set(read(OUT/'test-ids.json'));testrows=[r for r in allrows if r['id'] in testids];records={n:read(OUT/f'evaluation/{n}/summary.json') for n in names};boot=read(OUT/'paired-family-bootstrap-3000.json');baseboot=read(OUT/'baseline-bootstrap.json');full={n:predictions(n,allids) for n in names}
    test_ix=[i for i,c in enumerate(allids) if c in testids];test_predictions={n:p[test_ix] for n,p in full.items()};testboot=bootstrap(testrows,test_predictions,[(n,'Original-P8D') for n in names if n!='Original-P8D']);testboot['OOF']='Post-lock original 118 test, predictions from models fitted on 610 only; not OOF, not blind.';write(OUT/'post-lock-test-bootstrap.json',testboot)
    composite={}
    for n in names:
        ix={c:i for i,c in enumerate(ids)};composite[n]=np.array([full[n][i] if c in testids else records[n]['pred'][ix[c]] for i,c in enumerate(allids)])
    allcontrasts=[(n,'Original-P8D') for n in names if n!='Original-P8D']+[(n,'Base-P10') for n in names if n!='Base-P10']
    allboot=bootstrap(allrows,composite,allcontrasts);allboot['OOF']='Post-lock descriptive combination of 610 OOF and 118 final-test predictions; not 728 OOF; never used for selection';write(OUT/'post-lock-728-bootstrap.json',allboot)
    write(OUT/'post-lock-728-metrics.json',{n:metrics(allrows,p) for n,p in composite.items()})
    lines=['# P10 模型交付结果','',f'Final-P10 为 **{selected}**。生产拟合仅用原 610 谱；118 谱完整保留测试。610 开发集共 156 社区谱、454 仅官方谱，≥11 为 24 谱；测试集另有 21 社区、97 仅官方谱，≥11 为 3 谱。两组歌曲家族交叉为零。','',
    '按用户补充要求，所有候选晋级只看 610 的 3 seeds × 8 folds 歌曲家族 OOF，尺度、节点、Bonus 门槛和权重均只用当前训练折。最终规格锁定后才汇总 118 测试结果。118 曾被历史研究查看，不属于未见盲测。CI 为同一组 3000 次配对歌曲家族 bootstrap，seed=931，未校正多候选选择。','',
    '此前按初始任务完成的三个728基线仅保存在diagnostic-728，不用于晋级或交付。仅清洗Designant的首轮610结果保存在designant-only；最终基线和所有候选均在加入Lament Rain清洗后重新评估，物理参数和门控没有更改。原有 runs/baselines、P9、P9.5 记录保持不变。原P8D配方的610全量复现与本轮开始时线上P8D权重的预测最大差异为2.26×10⁻¹³。','',
    '## Designant 与 Lament Rain 数据清洗','', 'Designant 与 Lament Rain 均保留 Future、Beyond 的普通版和异象版预览。四组预览具有 Source、独立回放、AFF 事实和特征。残差以社区标签优先、否则用官方标签计算；前端官方差值单独显示。普通版剔除 Designant ArcTap 的输入与负荷；异象版仅预览，不进入训练、OOF 或官方定数对齐。Designant 在610训练清单只含Future、Beyond；Lament Rain 两难度均在610训练集。Designant PST、PRS 已从生产目录、静态产物和模式预览输入中移除，不拟合其定数。','',
    '|难度|普通判定数|异象判定数|普通/异象 scoreCount|P8D 未清洗 OOF残差|P8D 清洗 OOF残差|Base-P10 OOF残差|Final-P10 OOF残差|','|---|---:|---:|---|---:|---:|---:|---:|']
    deployment=ROOT/read(OUT/'delivery-audit.json')['snapshot'];prev=read(deployment/'preview-inputs.json');audit=read(OUT/'designant-audit.json')
    for c in prev['charts']:
        cid=c['id'];v=c['previews'];res=[]
        for n in ('Original-P8D','Ref-P8D-clean','Base-P10',selected):
            if cid in ids:
                i=ids.index(cid);r=rows[i];y=r['community'] if r['community'] is not None else r['official'];res.append(f'{records[n]["pred"][i]-y:+.6f}')
            else:res.append('N/A 未纳入训练')
        lines.append(f"|{cid}|{v['normal']['sourceJudgments']}|{v['anomaly']['sourceJudgments']}|{v['normal']['scoreCount']}/{v['anomaly']['scoreCount']}|"+'|'.join(res)+'|')
    lines+=['', '历史 +0.672314693 来自 P9.5 的 M1-log1 在 728 谱上的 OOF，不能与新 610 折表直接作配对统计。上表在同一 610 折表中比较清洗净收益。逐特征清洗前后数值完整保存在 designant-audit.json 和 lamentrain-audit.json；缺省AFF标头保留原谱输入语义；四个部署输入均显式指定普通模式，避免未声明模式的其他输入被连带改写。模式回放回归见authored-regression.json。PST、PRS 不再进入预览或评估输入。','',
    '|难度|input_rate 异象→普通|burst 异象→普通|aim 异象→普通|tech_event 异象→普通|arc_fixed 异象→普通|','|---|---:|---:|---:|---:|---:|']
    for c in read(OUT/'preview-inputs.json')['charts']:
        v=c['previews'];a=v['anomaly']['raw'];b=v['normal']['raw'];lines.append('|'+c['id']+'|'+'|'.join(f'{a[k]:.6f}→{b[k]:.6f}' for k in ('input_rate','burst_same_finger','aim_pure','tech_event','arc_fixed'))+'|')
    lines+=['','## 刷新后的 610 基线','', '|模型|分组|n|MAE|RMSE|Bias|P95|>0.43|Spearman|','|---|---|---:|---:|---:|---:|---:|---:|---:|']
    for n in ('Original-P8D','Ref-P8D-clean','Base-P10'):
        for g in ('all','community','officialOnly','<9','9–9.9','10–10.6','10.7–10.9','≥11'):
            v=records[n]['metrics'][g];lines.append(f"|{n}|{g}|{v['n']}|{v['mae']:.6f}|{v['rmse']:.6f}|{v['bias']:+.6f}|{v['p95']:.6f}|{v['extremeCount']}|{v['spearman']:.6f}|")
    lines+=['','|对比|ΔMAE [95% CI]|ΔRMSE [95% CI]|','|---|---|---|']
    for n,d in baseboot['contrasts'].items():lines.append('|'+n+'|'+fmt(d['all']['metrics']['mae'])+'|'+fmt(d['all']['metrics']['rmse'])+'|')
    lines+=['','## 物理体检','', '旧 burst 精确公式为每个同指相邻实际动作 max(0,0.13/Δstart−1)，在 2 秒窗口求和/2，再取时长加权上 20%（至少4秒），入模前开方。本轮仅将起步阈值改为 165ms / 180ms，并固定凸幂次 1.5。','',
    '|候选|慢对改手率（<9训练谱）|全部近距改手率（<9训练谱）|高速削减保留率（全728）|vexaria 最大漂移|完整回放|','|---|---:|---:|---:|---:|---:|']
    for n in ('B1f-q18','B1f-q16'):
        v=read(OUT/f'phase1-{n}.json');t=v['totals'];lines.append(f"|{n}|{t['slowNearChangeRate']:.4%}|{t['allNearChangeRate']:.4%}|{t['retention']:.4%}|{max(v['vexaria'].values()):.4%}|{v['replays']}|")
    lines+=['','慢对定义：原同指相邻实际输入、起点距离<0.15、IOI≥180ms。慢对与全部近距对的分母仅取610训练中的<9谱；高速保留率使用全728无标签物理事件。两个排指候选按本轮预注册要求均进入24折OOF，即使超过此前1%的慢对阈值。','',
    '|候选|Tempestissimo BYD触发率|≥11原值 P10/P50/P90|9–10原值 P10/P50/P90|≥10 与input_rate Spearman/Pearson|','|---|---:|---|---|---|']
    phys=read(OUT/'phase1-constructs.json')
    for n in ('burst_165','burst_180'):
        v=phys[n];lines.append(f"|{n}|{v['tempestTrigger']['trigger_'+n.split('_')[1]]:.4%}|"+'/'.join(f'{x:.4f}' for x in v['quantiles']['ge11'])+'|'+'/'.join(f'{x:.4f}' for x in v['quantiles']['9to10'])+f"|{v['ge10InputRateSpearman']:.4f}/{v['ge10InputRatePearson']:.4f}|")
    lines+=['','旧130ms触发率：8.0597%。','', '|候选|≥10 与旧aim Spearman|Tempestissimo/Sayonara 比值|旧比值|Phase1|24折OOF|','|---|---:|---:|---:|---|---|']
    for n in ('aim_gate_r35','aim_gate_r45'):
        v=phys[n];lines.append(f"|{n}|{v['oldSpearmanGe10']:.6f}|{v['tempestSayonaraRatio']:.6f}|{v['oldRatio']:.6f}|{'通过' if v['passed'] else '失败 <0.96'}|{'完成（仅诊断，不晋级）' if n in names and not v['passed'] else '完成' if n in names else 'N/A'}|")
    lines+=['','## 候选 24 折 OOF 与晋级','', '所有差值相对 Base-P10。两个aim候选按完整对比要求完成24折，但物理门槛失败，无论统计结果如何都不晋级或组合。防火墙要求社区和仅官方 MAE/RMSE 均无显著恶化，社区 RMSE/P95/极端谱数不增加；<9 MAE劣化≤0.003，<9和≥11绝对Bias均不增加。新增或改动特征训练折VIF最大值≤10，权重非负。','',
    '|模型|MAE|RMSE|ΔMAE [95% CI]|ΔRMSE [95% CI]|社区RMSE/P95/>0.43/Spearman|<9 ΔMAE|<9 Bias|≥11 Bias|VIF最大 input/aim/burst|防火墙|L2|','|---|---:|---:|---|---|---|---:|---:|---:|---|---|---|']
    for n in ['Base-P10']+[n for n in names if n not in ('Original-P8D','Ref-P8D-clean','Base-P10')]:
        v=records[n]['metrics'];cm=v['community'];di=decision['diagnostics'][n];g=decision['gates'].get(n);d=boot['contrasts'].get(n+' - Base-P10');dm=fmt(d['all']['metrics']['mae']) if d else '0';dr=fmt(d['all']['metrics']['rmse']) if d else '0';fire=(g.get('firewall',g.get('passed')) if g else True)
        lines.append(f"|{n}|{v['all']['mae']:.6f}|{v['all']['rmse']:.6f}|{dm}|{dr}|{cm['rmse']:.6f}/{cm['p95']:.6f}/{cm['extremeCount']}/{cm['spearman']:.6f}|{v['<9']['mae']-records['Base-P10']['metrics']['<9']['mae']:+.6f}|{v['<9']['bias']:+.6f}|{v['≥11']['bias']:+.6f}|"+'/'.join(f"{di['vif'][k]['max']:.3f}" for k in ('input_rate','aim_pure','burst_same_finger'))+f"|{fire}|{g['passed'] if g else '基线'}|")
    lines+=['','独立胜出模块：'+(', '.join(decision['independentWinners']) or '无')+'。联合候选：'+(', '.join(decision['joint']) or 'N/A，独立通过模块不足两路')+'。','', '|候选|分组|ΔMAE [95% CI]|ΔRMSE [95% CI]|','|---|---|---|---|']
    for n in names:
        if n in ('Original-P8D','Ref-P8D-clean','Base-P10'):continue
        for group in ('community','officialOnly','<9','≥11'):
            d=boot['contrasts'][n+' - Base-P10'][group]['metrics'];lines.append('|'+n+'|'+group+'|'+fmt(d['mae'])+'|'+fmt(d['rmse'])+'|')
    lines+=['','权重不出现反转；逐折两段系数、VIF、非负性与门控失败原因保存在 diagnostics/*.json 和 decision.json。','', '## 最终模型净收益','', '|口径|分组|原P8D MAE/RMSE|Final-P10 MAE/RMSE|ΔMAE [95% CI]|ΔRMSE [95% CI]|','|---|---|---|---|---|---|']
    for scope,rr,pp,bp in [('610 OOF',rows,{n:np.array(records[n]['pred']) for n in names},baseboot),('118 测试',testrows,test_predictions,testboot),('728 拼接描述',allrows,composite,allboot)]:
        if scope=='610 OOF':
            bb=bootstrap(rows,{n:records[n]['pred'] for n in ('Original-P8D',selected)},[(selected,'Original-P8D')]);bb['OOF']='610 family OOF';write(OUT/'final-oof-bootstrap.json',bb)
        else:bb=bp
        for group in ('all','community','officialOnly','<9','≥11'):
            a=metrics(rr,pp['Original-P8D'])[group];v=metrics(rr,pp[selected])[group];d=bb['contrasts'][selected+' - Original-P8D'][group]['metrics'];lines.append(f"|{scope}|{group} ({a['n']})|{a['mae']:.6f}/{a['rmse']:.6f}|{v['mae']:.6f}/{v['rmse']:.6f}|{fmt(d['mae'])}|{fmt(d['rmse'])}|")
    lines+=['','## 锁定后全 728 描述性对照','', '本表拼接610 OOF与118测试，社区177谱、仅官方551谱；仅作锁定后检查，不用于候选晋级，不冒称728 OOF。下列差值相对Base-P10。','', '|候选|全728 ΔMAE [95% CI]|全728 ΔRMSE [95% CI]|社区177 RMSE/P95/>0.43/Spearman|仅官方551 MAE/RMSE|<9 Bias|≥11 Bias|','|---|---|---|---|---|---:|---:|']
    for n in names:
        mm=metrics(allrows,composite[n]);d=allboot['contrasts'].get(n+' - Base-P10',{}).get('all',{}).get('metrics');c=mm['community'];o=mm['officialOnly'];dm=fmt(d['mae']) if d else '0';dr=fmt(d['rmse']) if d else '0'
        lines.append(f"|{n}|{dm}|{dr}|{c['rmse']:.6f}/{c['p95']:.6f}/{c['extremeCount']}/{c['spearman']:.6f}|{o['mae']:.6f}/{o['rmse']:.6f}|{mm['<9']['bias']:+.6f}|{mm['≥11']['bias']:+.6f}|")
    model=read(deployment/'model.json');lines+=['','|谱面难度|普通版预测|异象版预测|异象−普通|官方定数|','|---|---:|---:|---:|---:|'];designant={}
    for c in prev['charts']:
        a=ind.point_details(transform_raw(c['previews']['normal']['raw'],model),model)['estimate'];b=ind.point_details(transform_raw(c['previews']['anomaly']['raw'],model),model)['estimate'];designant[c['id']]=dict(normal=a,anomaly=b,official=c['catalog']['official']);lines.append(f"|{c['id']}|{a:.6f}|{b:.6f}|{b-a:+.6f}|{c['catalog']['official']}|")
    write(OUT/'designant-final-predictions.json',designant)
    delivery=read(OUT/'delivery-audit.json')
    lines+=['','异象版仅作输入压力预览，红框保留，不显示官方差值。普通版在现有谱面名单内显示官方差值。PST、PRS 已移除；生产静态目录为728谱，模型权重与其余728谱预测均未变化。','', '## 交付和验证','',
    f"生产模型：{delivery['modelVersion']}；610训练、118测试；728生产输入重新回放，另含8份模式预览。",
    f"生产推理与全量拟合最大误差 {delivery['inferenceMaxError']:.3g}；只读基线对账误差 {delivery['baselineMaxError']:.3g}。归档：{delivery['baseline']}。",'']
    if (OUT/'validation.json').exists():
        validation=read(OUT/'validation.json');lines+=['|验证|结果|','|---|---|']
        for name,value in validation.items():lines.append('|'+name+'|'+str(value)+'|')
    lines+=['','完整数值检查见 final-numerical-audit.json，本轮异象前端证据见 runtime/verification/anomaly/（verification.json、桌面与移动截图）；历史浏览器证据见 browser/ 与 screenshots/，Git核验见 git-final.txt。逐折模型与预测留在本轮目录；本地提交仅纳入代码、模型、前端产物与精炼报告，不纳入大缓存。']
    (OUT/'REPORT.md').write_text('\n'.join(lines)+'\n')
    print('REPORT',selected,flush=True)
if __name__=='__main__':main()
