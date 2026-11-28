"""Run isolated study tests without editing the forbidden shared test manifest.

The normal npm entry point rejects unregistered new study test files. This
runner records that limitation and explicitly classifies them in memory. It
runs the existing tests unchanged, with the same environment and native tests.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import unittest

from arcaea.common.paths import ROOT
from arcaea.common.runtime import atomic_json, guard_resources

EXTRA = ['tests/demands/test_parta_v4_reading.py',
         'tests/demands/test_parta_v4_hand.py',
         'tests/model/test_parta_v4_structure.py']
OUT = ROOT/'runs/parta-v4-studies/review'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--groups',default='product,model,research,study')
    args=parser.parse_args()
    guard_resources()
    sys.path.insert(0,str(ROOT))
    os.environ.setdefault('ANALYZER_TEST_BINARY',str(ROOT/'build/current/analyzer-server'))
    os.environ.setdefault('ARCAEA_TEST_BINARY',os.environ['ANALYZER_TEST_BINARY'])
    suites=json.loads((ROOT/'config/tests.json').read_text())
    listed=[p for values in suites.values() for p in values]
    actual={p.relative_to(ROOT).as_posix() for p in (ROOT/'tests').rglob('*')
            if p.is_file() and ((p.name.startswith('test_') and p.suffix=='.py'
            and p.name!='test_support.py') or p.suffix in ('.cpp','.mjs'))}
    if len(set(listed))!=len(listed) or actual!=set(listed)|set(EXTRA):
        raise ValueError('Study verification inventory differs from declared three new modules')
    suites['study']=EXTRA
    previous=json.loads((OUT/'verification.json').read_text()) if (OUT/'verification.json').exists() else {}
    process=dict(pid=os.getpid(),pgid=os.getpgid(0),started=time.time(),groups=args.groups.split(','))
    report=dict(previous,format='parta-v4-software-verification/1',groups=previous.get('groups',{}),
                normalNpmEntry='Blocked by unregistered study tests; config edits forbidden by study instructions',
                extraTests=EXTRA,productionModified=False,
                process=process,runs=previous.get('runs',[])+[process])
    atomic_json(OUT/'verification.json',report)
    for group in args.groups.split(','):
        guard_resources()
        if group=='product':
            native=subprocess.run(['ctest','--test-dir',str(ROOT/'build/current'),
                                   '--output-on-failure'],cwd=ROOT)
            report['nativePassed']=native.returncode==0
            if native.returncode:
                atomic_json(OUT/'verification.json',report)
                return native.returncode
        names=[str(Path(p).with_suffix('')).replace('/','.') for p in suites[group]
               if p.endswith('.py')]
        started=time.monotonic()
        result=unittest.TextTestRunner(verbosity=2).run(unittest.TestLoader().loadTestsFromNames(names))
        report['groups'][group]=dict(passed=result.wasSuccessful() and not result.skipped,
                                    tests=result.testsRun,skipped=len(result.skipped),
                                    failures=len(result.failures),errors=len(result.errors),
                                    seconds=time.monotonic()-started)
        atomic_json(OUT/'verification.json',report)
        if not report['groups'][group]['passed']:
            return 1
    return 0


if __name__=='__main__':
    raise SystemExit(main())
