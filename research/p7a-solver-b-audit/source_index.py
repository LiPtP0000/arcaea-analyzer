"""Source/rule index without content hashes or changes to existing files."""
from audit import *
files=sorted(set((ROOT/'src/arcaea/execution').glob('*.cpp'))|set((ROOT/'src/arcaea/execution').glob('*.hpp'))|{ROOT/p for p in ['src/arcaea/aff/parse.cpp','src/arcaea/judgment/source.cpp','src/arcaea/judgment/geometry.cpp','src/arcaea/demands/extract.cpp','src/arcaea/demands/aggregate.cpp','runs/p2-xray-joint/features.py','research/p6-systematic/local_physics.py','research/ten-domain-rebuild/features.py','research/p4-decoupling/physical.py','research/p5-pruned-candidate/pruned.py']})
records=[];expressions=[]
pattern=re.compile(r'cost|penalty|score|prior|rank|objective|Weight|nearTie|burdenBudget|redline',re.I)
for p in files:
    text=p.read_text();lines=text.splitlines();rel=str(p.relative_to(ROOT));st=p.stat()
    functions=[]
    for i,line in enumerate(lines,1):
        if re.match(r'^(?:[\w:<>,&*]+\s+)+[\w:]+\([^;]*',line) and not line.startswith(('return','namespace')):
            functions.append(dict(line=i,declaration=line.strip()))
        if pattern.search(line) and len(line)<1800:expressions.append(f'{rel}:{i}: {line.strip()}')
    records.append(dict(file=rel,lines=len(lines),size=st.st_size,mtime_ns=st.st_mtime_ns,functions=functions))
write('source_index.json',dict(format='p7a-source-index/1',files=records,contentHashesUsed=False))
write('source_rules_snapshot.json',{name:read(ROOT/'rules'/(name+'.json')) for name in ('judgment','execution','techniques')})
(OUT/'solver_scoring_expressions.txt').write_text('\n'.join(expressions)+'\n')
write('source_read_write_audit.json',dict(reads=READS,writes=sorted(set(WRITES))))
print('indexed',len(files),'files',len(expressions),'scoring lines')
