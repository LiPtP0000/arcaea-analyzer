"""Assemble reviewable CSVs and the development-study overview, without rollout."""
import csv
from pathlib import Path

from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json
from arcaea.model.independent import read

OUT=ROOT/'runs/parta-v4-studies/review'
STRUCTURE=OUT.parent/'structure'


def csv_file(path,rows):
    with path.open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader();writer.writerows(rows)


def main():
    reading=read(ROOT/'docs/benchmarks/parta-v4-reading.json')
    hand=read(ROOT/'docs/benchmarks/parta-v4-hand.json')
    structure=read(ROOT/'docs/benchmarks/parta-v4-structure.json')
    verified=read(OUT/'artifact-review.json')
    software=read(OUT/'verification.json')
    if reading['status']!='complete' or hand['status']!='completed' or not verified['passed']:
        raise ValueError('All three studies must finish before the overview')
    for group in software['groups'].values():
        if not group['passed']:raise ValueError('Software verification incomplete')
    table=[];runs={};certificates=[]
    for name in ('parent','retrain'):
        result=read(STRUCTURE/(name+'-cv.json'))
        table.append(dict(name=name,communityMAE=result['metrics']['community']['mae'],
                          officialOnlyMAE=result['metrics']['officialOnly']['mae'],scope='Production grouped CV'))
    for entry in structure['cvTable']:
        certificates.extend(read(STRUCTURE/(entry['name']+'-cv.json'))['solverCertificates'])
    for name in ('reading-profile','hand-bundle','combined-profile','combined-drop-anchors'):
        directory=STRUCTURE/'integration'/name
        report=read(directory/'report.json');result=read(directory/'cv-result.json')
        if not result['complete'] or result['failedFolds']:
            raise ValueError('Integrated CV incomplete: '+name)
        certificates.extend(result['solverCertificates']);runs[name]=report
        m=result['metrics']
        table.append(dict(name=name,communityMAE=m['community']['mae'],officialOnlyMAE=m['officialOnly']['mae'],scope='Sensitivity only' if 'drop-anchors' in name else 'Production grouped CV'))
    for cert in certificates:
        if cert['relativeStationarity']>2e-5 or cert['maximumPrimalViolation']>1e-7 or cert['maximumComplementarity']>1e-6:
            raise ValueError('Invalid fold optimality certificate')
    csv_file(OUT/'cv-comparison.csv',table)
    eligible=[r for r in table if r['name'] in ('reading-profile','hand-bundle','combined-profile')]
    best=min(eligible,key=lambda r:(r['communityMAE'],r['officialOnlyMAE']))['name']
    for filename,name in [('combined-top10.csv','combined-profile'),('best-study-top10.csv',best)]:
        csv_file(OUT/filename,[{k:r[k] for k in ('chartId','title','difficulty','split','community','predicted','residual')}
                               for r in runs[name]['top10']])
    r_audit={r['chartId']:r for r in reading['constructAudit']}
    h_audit={r['chartId']:r for r in hand['audit']}
    audit=[]
    for r in runs['combined-profile']['audit']:
        cid=r['chartId'];a=r_audit[cid]['measures'];b=h_audit[cid]
        decoy=a['decoy_m0.0_w1000_d0.15_s0'];hidden=a['arc_hidden_clearlead']
        hard=b['values']['hardcarry_rate'];cross=b['values']['backhand_depth']
        audit.append(dict(chartId=cid,title=r['title'],difficulty=r['difficulty'],
                          decoy=decoy['value'],decoyPercentile=decoy['percentile'],
                          hiddenArcHead=hidden['value'],hiddenPercentile=hidden['percentile'],
                          backhandDepth=cross['value'],backhandPercentile=cross['percentile'],
                          affectedAimOpportunities=b['planAudit']['backhand']['affectedAimOpportunities'],
                          hardcarryRate=hard['value'],hardcarryPercentile=hard['percentile'],
                          combinedPrediction=r['predicted'],community=r['community'],residual=r['residual']))
    if len(audit)!=9 or len({r['chartId'] for r in audit})!=9:
        raise ValueError('Exactly nine independent named audits required')
    csv_file(OUT/'construct-audit.csv',audit)
    files=['src/arcaea/demands/parta_v4_reading.py','src/arcaea/demands/parta_v4_hand.py']
    files+=['src/arcaea/model/parta_v4_'+name+'.py' for name in
            ('reading_study','hand_study','cv','structure','explain','integrate','verify','review','summary')]
    files+=['tests/demands/test_parta_v4_reading.py','tests/demands/test_parta_v4_hand.py',
            'tests/model/test_parta_v4_structure.py']
    files+=['docs/benchmarks/parta-v4-'+name+'.json' for name in ('reading','hand','structure','overview')]
    result=dict(format='parta-v4-overview/1',status='complete-isolated-studies',
                data=dict(charts=610,train=510,validation=100,community=156,officialOnly=454,sealedUsed=False),
                productionChanged=False,BChanged=False,featureCounts=dict(reading=65,hand=17),
                cv=table,verifiedProductionFoldFits=len(certificates),failedFits=0,
                combinedPairedVsOriginal=runs['combined-profile']['pairedVsParent'],
                combinedPairedVsRetrain=runs['combined-profile']['pairedVsRetrain'],
                bestStudyPointEstimate=best,bestPointEstimateMeaning='Lowest community grouped-CV mean among study profiles; selection remains exploratory and does not establish superiority to the original model.',
                conclusion='No demonstrated community superiority to the original production model. Keep new constructs as research candidates. Eight-load grouping with a separate density base reconciles exactly without changing the AFF-independent S index.',
                constructAudit=audit,softwareVerification=software,artifactReview=verified,
                limitations=['All folds and grid selection reuse development data, not new independent heldout evaluation.',
                             'Shared ridge screening and production monotone fits are separate protocols.',
                             'Selected confidence intervals do not correct for searching many candidates.',
                             'Fixed-camera finite-sampling visibility and chosen-B hardcarry are proxies, not human-effort proofs.',
                             'No shared config edits were allowed; the normal npm entry needs the three new tests registered at integration. The independent runner exercised original suites and study tests unchanged.'],
                reports={name:'docs/benchmarks/parta-v4-'+name+'.json' for name in ('reading','hand','structure')},
                filesCreated=files,
                artifacts=dict(cv='runs/parta-v4-studies/review/cv-comparison.csv',
                    audit='runs/parta-v4-studies/review/construct-audit.csv',
                    top10='runs/parta-v4-studies/review/combined-top10.csv',
                    bestStudyTop10='runs/parta-v4-studies/review/best-study-top10.csv',
                    frameCaches='runs/parta-v4-studies/{reading,hand}/frames/*.json.gz',
                    fullIntegrated='runs/parta-v4-studies/structure/integration/combined-profile/'))
    atomic_json(ROOT/'docs/benchmarks/parta-v4-overview.json',result)
    print('Three-study overview, CV comparison, nine-chart audit and both top-ten CSVs saved')


if __name__=='__main__':main()
