"""JSON records without CPython's x87 dtoa path on this WSL runtime.

The optional native codec lives in build/json-tools, isolated from minerU's core
packages. Small/portable environments can still use the standard library.
"""
import json as _standard
import math
from pathlib import Path
import sys

from arcaea.common.paths import ROOT
_directory=ROOT/'build/json-tools'
if _directory.is_dir():sys.path.insert(0,str(_directory))
try:
    import orjson as _native
except ImportError:
    _native=None
JSONDecoder=_standard.JSONDecoder
JSONDecodeError=_standard.JSONDecodeError
BACKEND='orjson' if _native else 'stdlib'


def loads(value,**kwargs):
    return _native.loads(value) if _native and not kwargs else _standard.loads(value,**kwargs)


def _finite(value):
    if isinstance(value,float):
        if not math.isfinite(value):raise ValueError('Nonfinite JSON number')
    elif isinstance(value,dict):
        for v in value.values():_finite(v)
    elif isinstance(value,(list,tuple)):
        for v in value:_finite(v)


def dumps(value,ensure_ascii=True,allow_nan=True,indent=None,sort_keys=False,separators=None,**kwargs):
    if not _native:return _standard.dumps(value,ensure_ascii=ensure_ascii,allow_nan=allow_nan,indent=indent,sort_keys=sort_keys,separators=separators,**kwargs)
    if not allow_nan:_finite(value)
    options=(_native.OPT_INDENT_2 if indent else 0)|(_native.OPT_SORT_KEYS if sort_keys else 0)
    def scalar(item):
        if isinstance(item,float):converted=float(item)
        elif type(item).__module__.split('.')[0]=='numpy' and getattr(item,'shape',None)==():converted=item.item()
        else:raise TypeError('Unsupported JSON value: '+type(item).__name__)
        if not allow_nan:_finite(converted)
        return converted
    return _native.dumps(value,option=options,default=scalar).decode('utf8')


def dump(value,stream,**kwargs):stream.write(dumps(value,**kwargs))
def load(stream,**kwargs):return loads(stream.read(),**kwargs)
