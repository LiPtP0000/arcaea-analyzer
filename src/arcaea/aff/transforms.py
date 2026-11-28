"""Lossless AFF statement arguments for finite, explicitly classified audits."""
from __future__ import annotations
import copy,re,random

VARIANTS=('shift','shuffle','regroup','noinput','mirror')
def parse_text(text):
    match=re.search(r'(?m)^\s*-\s*$',text)
    if not match:raise ValueError('Missing AFF header separator')
    prefix=text[:match.end()]+'\n';body=text[match.end():];pos=0
    def space():
        nonlocal pos
        while pos<len(body):
            if body[pos].isspace():pos+=1
            elif body.startswith('//',pos):
                end=body.find('\n',pos);pos=len(body) if end<0 else end+1
            else:break
    def enclosed(left,right):
        nonlocal pos
        if pos>=len(body) or body[pos]!=left:raise ValueError('Expected '+left)
        pos+=1;start=pos;depth=1
        while pos<len(body):
            if body[pos]==left:depth+=1
            if body[pos]==right:
                depth-=1
                if depth==0:
                    result=body[start:pos];pos+=1;return result
            pos+=1
        raise ValueError('Unclosed '+left)
    def nodes(nested=False):
        nonlocal pos
        result=[]
        while True:
            space()
            if pos==len(body):
                if nested:raise ValueError('Unclosed group')
                return result
            if body[pos]=='}':
                if not nested:raise ValueError('Unexpected group end')
                pos+=1;space()
                if pos<len(body) and body[pos]==';':pos+=1
                return result
            start=pos
            while pos<len(body) and (body[pos].isalnum() or body[pos]=='_'):pos+=1
            kind=body[start:pos] or 'tap';space();args=enclosed('(',')');space()
            if kind=='timinggroup':
                if body[pos]!='{':raise ValueError('Expected group body')
                pos+=1;result.append(dict(kind=kind,args=args,nodes=nodes(True)));continue
            child=enclosed('[',']') if pos<len(body) and body[pos]=='[' else None;space()
            if pos>=len(body) or body[pos]!=';':raise ValueError('Expected statement semicolon')
            pos+=1;result.append(dict(kind=kind,args=[x.strip() for x in args.split(',')],raw=args,child=child))
    return dict(prefix=prefix,nodes=nodes())

def leaves(nodes):
    for node in nodes:
        if node['kind']=='timinggroup':yield from leaves(node['nodes'])
        else:yield node

def serialize(program):
    def emit(node):
        if node['kind']=='timinggroup':return 'timinggroup('+node['args']+'){\n'+''.join(emit(n) for n in node['nodes'])+'};\n'
        name='' if node['kind']=='tap' else node['kind']
        arguments=','.join(node['args']) if node['kind'] in ('tap','hold','arc','timing','camera','scenecontrol') else node['raw']
        return name+'('+arguments+')'+('['+node['child']+']' if node['child'] is not None else '')+';\n'
    return program['prefix']+''.join(emit(n) for n in program['nodes'])

def simple(program):
    allowed={'tap','hold','arc','timing'}
    def check(nodes):
        for n in nodes:
            if n['kind']=='timinggroup':
                if n['args'].strip() not in ('','noinput') or not check(n['nodes']):return False
            elif n['kind'] not in allowed:return False
        return True
    return check(program['nodes'])

def transform(program,variant,seed=1704):
    if variant not in VARIANTS:raise ValueError('Unknown transformation')
    out=copy.deepcopy(program);notes={'tap','hold','arc'}
    if variant in ('shift','mirror') and not simple(out):return None,'requires no camera/display/unknown/rotation semantics'
    if variant=='regroup':
        if not simple(out):return None,'requires simple timing groups and no display semantics'
        moved=[n for n in out['nodes'] if n['kind'] in notes]
        if not moved:return None,'no root notes'
        timing=[copy.deepcopy(n) for n in out['nodes'] if n['kind']=='timing']
        if not timing:return None,'no root timing'
        out['nodes']=[n for n in out['nodes'] if n['kind'] not in notes]+[dict(kind='timinggroup',args='',nodes=timing+moved)]
    elif variant=='noinput':
        cloned=[copy.deepcopy(n) for n in leaves(out['nodes']) if n['kind'] in notes]
        timing=[copy.deepcopy(n) for n in out['nodes'] if n['kind']=='timing']
        out['nodes'].append(dict(kind='timinggroup',args='noinput',nodes=timing+cloned))
    elif variant=='shuffle':
        rng=random.Random(seed)
        def shuffle(nodes):
            indices=[i for i,n in enumerate(nodes) if n['kind'] in notes];pool=[nodes[i] for i in indices];rng.shuffle(pool)
            for i,n in zip(indices,pool):nodes[i]=n
            for n in nodes:
                if n['kind']=='timinggroup':shuffle(n['nodes'])
        shuffle(out['nodes'])
    else:
        def num(value):return format(value,'.12g')
        for n in leaves(out['nodes']):
            a=n['args'];kind=n['kind']
            if variant=='mirror':
                if kind in ('tap','hold'):a[1 if kind=='tap' else 2]=num(5-float(a[1 if kind=='tap' else 2]))
                elif kind=='arc':
                    a[2]=num(1-float(a[2]));a[3]=num(1-float(a[3]));color=float(a[7])
                    if color in (0,1):a[7]=num(1-color)
            else:
                change=lambda t:float(t)+10000
                a[0]=num(change(a[0]))
                if kind in ('hold','arc'):a[1]=num(change(a[1]))
                if n['child'] is not None:
                    n['child']=re.sub(r'arctap\(\s*([^)]*)\)',lambda m:'arctap('+num(change(m[1]))+')',n['child'])
    return out,None

def normalized_events(parsed,exclude_noinput=False):
    # Group IDs and source order are serialization details. Keep all actual
    # note fields (including unknown raw args) and inherited noinput semantics.
    def canonical(v):
        if isinstance(v,dict):return ('dict',tuple((k,canonical(v[k])) for k in sorted(v)))
        if isinstance(v,list):return ('list',tuple(map(canonical,v)))
        if isinstance(v,(int,float)):return ('number',float(v))
        return ('string',str(v))
    events=[]
    for original in parsed['events']:
        if exclude_noinput and original.get('noinput'):continue
        e=dict(original);e.pop('group',None);events.append(canonical(e))
    return sorted(events)
