"""Render final findings from audited artifacts; no fitting or selection."""
from engine import *
import csv

def main():
 m=s.read(OUT/'metrics.json');a=s.read(OUT/'audit.json');path=OUT/'P7B_REPORT.md';text=path.read_text();start='<!-- P7B audited findings -->';end='<!-- /P7B audited findings -->'
 if start in text:text=text.split(start)[0]+text.split(end)[1]
 mm=m['metrics'];h=m['health'];maxspread=max(a['records'],key=lambda q:q['objectiveSpread'])
 rows=list(csv.DictReader((OUT/'multifinger-all.csv').open()));wanted=['testify:beyond','pentiment:beyond','lamentrain:beyond','viciousheroism:beyond','genocider:future'];lookup={q['id']:q for q in rows}
 block=[start,'## 结果解读与指定多指谱补表','','F2b相对B2-rate：社区MAE增加0.022202，95%CI [0.006957, 0.037366]；RMSE增加0.032771，95%CI [0.017794, 0.046646]。官方两项显著改善，但社区精度和结构门禁失败。Testify残差−0.378928→−0.268874，高端偏差−0.101085→−0.057681；代价包括极端谱10→15、全集极差1.942011→2.180746、主极差1.228683→1.462287。节奏轴18/24折有效归零，多指项24/24折常数，不能推荐。','','M1a的社区MAE差值CI跨0，且多指项1/24折常数；M1b保住结构并小幅改善官方误差，但社区误差未改善，Testify及高端偏差均变差。解除物理加分上限在本组特征和损失下未能解决目标谱天花板。','','T2a-B2-q1.5的社区MAE差值−0.005341，95%CI [−0.008994, −0.001706]；RMSE差值区间跨0。官方MAE增加0.004426，95%CI [0.001400, 0.007509]；官方RMSE增加0.006617，95%CI [0.003150, 0.010137]。主分布极差略减，但全集极差上升且防火墙失败。LDS没有同时改善Testify、整体精度和高端偏差。','','多初值并非全部收敛到同一目标值。已接受的局部KKT解之间最大目标差为'+f'{maxspread["objectiveSpread"]:.9g}（{maxspread["candidate"]}，fold {maxspread["fold"]}）。最终选取每折通过KKT者中目标最小的解；独立KKT只证明局部必要条件，不能证明全局最优。'+f'最终数值梯度/Jacobian最大差{a["maxNumericalGradientDifference"]:.3g}，OOF预测重放最大差{a["maxPredictionDifference"]:.3g}。','','下面五张指定谱单独列出；Vicious [ANTi] Heroism BYD未进入按功率排序的Top15，因此保留原排名并补表，不人为改动Top15。','','| 谱 | 最大并发指 | 功率 | M1a贡献 | M1b贡献 | M1a残差 | M1b残差 |','|---|---|---|---|---|---|---|']
 for cid in wanted:
  q=lookup[cid];block.append('| '+' | '.join([cid]+[f'{float(q[k]):.6f}' for k in ['maxFingers','power','M1a_bonus','M1b_bonus','M1a_residual','M1b_residual']])+' |')
 block+=['','未运行npm test及npm run test:research：既有测试会写入build/current/Testing、runtime或旧研究目录，超出本轮隔离写入范围。P7B语法检查与独立研究审计通过；这不等于全库测试通过。',end,'']
 path.write_text(text.replace('## 验证与客观建议','\n'.join(block)+'\n## 验证与客观建议'))
if __name__=='__main__':main()
