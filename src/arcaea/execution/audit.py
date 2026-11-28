"""Read-only corpus audit of saved source/plan/replay artifacts, without ML."""
from collections import Counter
import gzip
from pathlib import Path
import sqlite3
import time

from arcaea.common import json_codec as json
from arcaea.common.runtime import atomic_json,guard_resources
from arcaea.execution.explain import explain


def audit_run(directory,details=None):
    directory=Path(directory).resolve()
    manifest=json.loads((directory/'manifest.json').read_bytes())
    definitions=manifest['configuration']['rules']['techniques.json']
    db=sqlite3.connect((Path(manifest['dataDirectory'])/'index.sqlite3').as_uri()+'?mode=ro',uri=True)
    if details:details=Path(details).resolve();details.mkdir(parents=True,exist_ok=True)
    rows=[];started=time.monotonic()
    def artifact(stage,key):
        found=db.execute('SELECT path FROM artifacts WHERE stage=? AND key=?',(stage,key)).fetchone()
        if not found:raise ValueError('Missing indexed '+stage+' artifact: '+key)
        with gzip.open(found[0],'rb') as stream:
            body=stream.read(128*1024**2+1)
        if len(body)>128*1024**2:raise ValueError('Stage artifact exceeds128MiB audit bound')
        return json.loads(body)
    completed={row['id']:row for row in manifest['rows']}
    try:
        for i,item in enumerate(manifest['configuration']['inputs']):
            guard_resources()
            saved=completed.get(item['id']);row=dict(id=item['id'],path=item['path'],status='pending')
            if saved is None:rows.append(row);continue
            row.update(status=saved['status'],artifacts=saved.get('artifacts',{}))
            if 'execution' not in row['artifacts']:
                row.update(handPolicy='not-evaluated',explanationStatus='not-evaluated',reason=saved.get('error',saved.get('issues','Execution artifact unavailable')))
                rows.append(row);continue
            try:
                source=artifact('judgment',row['artifacts']['judgment'])
                plan=artifact('execution',row['artifacts']['execution'])
                if 'taxonomy' not in definitions:
                    raise ValueError('This run predates executable technique definitions; no retrospective acceptance is inferred')
                value=explain(source,plan,plan['report'],definitions)
                row.update(legalityStatus=value['legalityStatus'],handPolicy=value['handPolicy'],
                    explanationStatus=value['explanationStatus'],globalDyeAudit=value['globalDyeAudit'],
                    ledger=value['ledger'],counts=value['counts'],dyeAmbiguities=len(value['dyeAmbiguities']),
                    mechanismUncertainty=value['mechanismUncertainty'],referenceStatus='not-evaluated',bAccepted=False)
                if details:
                    path=details/(f'{i+1:04}.json.gz')
                    with gzip.open(path,'wb') as stream:stream.write(json.dumps(dict(id=item['id'],**value)).encode())
                    row['details']=str(path)
            except (ValueError,OSError,KeyError) as error:
                row.update(status='audit-error',error=str(error),handPolicy='not-evaluated',explanationStatus='not-evaluated')
            rows.append(row)
    finally:db.close()
    counts={name:dict(Counter(r.get(name,'not-evaluated') for r in rows)) for name in
            ('status','legalityStatus','handPolicy','explanationStatus','globalDyeAudit','referenceStatus')}
    return dict(format='execution-corpus-audit/1',run=str(directory),seconds=time.monotonic()-started,
        total=len(manifest['configuration']['inputs']),completed=len(manifest['rows']),rows=rows,counts=counts,
        dataPolicy=dict(humanAnnotations=False,officialConstants=False,communityConstants=False,learnedPolicy=False),
        bAcceptance=dict(accepted=False,referenceRoles='not-evaluated',
            requiredGates=['complete-source-replay','two-index-or-necessity-certificate','traceable-technique',
                           'mechanism-uncertainty-resolved','development-and-heldout-reference-roles','all-frozen-corpus-rows']))


def main(args):
    result=audit_run(args.run,args.details)
    if args.output:atomic_json(args.output,result)
    print(json.dumps({k:result[k] for k in ('format','total','completed','seconds','counts','bAcceptance')},indent=2))
    if args.output:print('Report: '+str(args.output))
    return 1 if any(r.get('legalityStatus')!='valid' or r.get('handPolicy')=='two-index-search-unresolved' or
                    r.get('explanationStatus')!='trace-complete' or r.get('globalDyeAudit')!='conservative-witness'
                    for r in result['rows']) else 0
