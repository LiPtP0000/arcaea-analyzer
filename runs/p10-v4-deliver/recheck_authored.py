"""Regression for explicit previews and authored Designant effects elsewhere."""
from common import *
from arcaea.app.pipeline import native
from solver_b import replay_pass

def main():
    cases=[]
    for c in read(OUT/'preview-inputs.json')['charts']:
        for mode,r in c['previews'].items():cases.append((c['id']+' '+mode,Path(r['input'])))
    for difficulty in ('future','beyond'):cases.append(('authored effects '+difficulty,ROOT/f'runs/a-deployment-728-parta-v2/inputs/lamentrain--{difficulty}'))
    records=[]
    for tag,folder in cases:
        source=native('judgment',folder/'chart.aff',work=OUT/'workers');previous=read(folder/'source.json.gz')
        for key in ('objects','judgments','scoreCount'):assert source[key]==previous[key],(tag,key)
        checked=native('check',folder/'chart.aff',plan=read(folder/'execution.json.gz'),work=OUT/'workers');assert replay_pass(checked),tag
        records.append(dict(case=tag,judgments=len(source['judgments']),scoreCount=source['scoreCount'],replayPassed=True));print('PASS',tag,flush=True)
    write(OUT/'authored-regression.json',dict(passed=True,cases=records))
if __name__=='__main__':main()
