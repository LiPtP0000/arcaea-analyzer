"""Explicit ownership of current stage tests; archived workflow tests stay archived."""
from collections import Counter
import os
from pathlib import Path
import subprocess
import sys
import time
import unittest

from arcaea.common.paths import ROOT
from arcaea.common import json_codec as json
from arcaea.app.pipeline import configuration


def inventory():
    suites = json.loads((ROOT/'config/tests.json').read_bytes())
    listed = [p for values in suites.values() for p in values]
    actual = {p.relative_to(ROOT).as_posix() for p in (ROOT/'tests').rglob('*') if p.is_file() and
              ((p.name.startswith('test_') and p.suffix=='.py' and p.name!='test_support.py') or p.suffix in ('.cpp','.mjs'))}
    if len(set(listed))!=len(listed) or set(listed)!=actual:
        raise ValueError(f'Test inventory mismatch: unclassified={sorted(actual-set(listed))}, missing={sorted(set(listed)-actual)}')
    return suites


def main(args):
    suites = inventory()
    if args.list: print(json.dumps(suites,indent=2)); return 0
    build_directory=(ROOT/configuration()['engine']).parent
    sys.path.insert(0,str(ROOT)); os.environ.setdefault('ANALYZER_TEST_BINARY',str(build_directory/'analyzer-server'))
    os.environ.setdefault('ARCAEA_TEST_BINARY',os.environ['ANALYZER_TEST_BINARY'])
    if args.suite=='native-core':
        return subprocess.run(['ctest','--test-dir',str(build_directory),'-R','^native-core$','--output-on-failure'],cwd=ROOT).returncode
    selected = ['product','model','research','browser','formulas'] if args.suite=='all' else [args.suite]
    selected = [part for group in selected for part in ([group, 'product-pytest'] if group == 'product' else [group])]
    for group in selected:
        if group=='product-pytest':
            env = dict(os.environ, PYTHONPATH=str(ROOT/'src'))
            result = subprocess.run([sys.executable, '-m', 'pytest', '-q', *suites[group]], cwd=ROOT, env=env)
            if result.returncode: return result.returncode
        elif group=='browser':
            result = subprocess.run(['node','--single-threaded',str(ROOT/'src/arcaea/app/browser.mjs')],cwd=ROOT)
            if result.returncode: return result.returncode
        elif group=='formulas':
            result = subprocess.run(['node','--single-threaded',str(ROOT/'src/arcaea/app/formulas.mjs'),'--summary'],cwd=ROOT)
            if result.returncode: return result.returncode
        else:
            if group=='product':
                result = subprocess.run(['ctest','--test-dir',str(build_directory),'--output-on-failure'],cwd=ROOT)
                if result.returncode:return result.returncode
            names = [str(Path(p).with_suffix('')).replace('/','.') for p in suites[group] if p.endswith('.py')]
            started = time.monotonic()
            test_suite = unittest.TestLoader().loadTestsFromNames(names)
            result = unittest.TextTestRunner(verbosity=2).run(test_suite)
            passed = result.wasSuccessful() and not result.skipped and result.testsRun>0
            print(json.dumps(dict(suite=group,passed=passed,tests=result.testsRun,skipped=len(result.skipped),seconds=time.monotonic()-started)),flush=True)
            if not passed:return 1
    return 0
