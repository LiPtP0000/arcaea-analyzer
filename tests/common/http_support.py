"""Isolated native API tests; no production database or migration receipt."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
from arcaea.common import json_codec as json
import os
from pathlib import Path
import signal
import shutil
import socket
import subprocess
import tempfile
import time
import unittest
import urllib.error
import urllib.request
from tests.common.model_support import model_bundle

ROOT = PROJECT_ROOT
HTTP = urllib.request.build_opener(urllib.request.ProxyHandler({}))
AFF = 'AudioOffset:0\n-\ntiming(0,180,4);(0,1);(100,2);(200,3);'


class NativeServer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(dir=ROOT / 'runtime', prefix='http-test-')
        cls.root = Path(cls.temp.name) / 'source'
        cls.root.mkdir()
        for source in ROOT.iterdir():
            if source.name not in ('runtime', 'build', '.git', 'models'):
                (cls.root / source.name).symlink_to(source, target_is_directory=source.is_dir())
        shutil.copytree(ROOT/'models', cls.root/'models')
        chosen = model_bundle()
        target=cls.root/'models'/chosen['modelVersion']/'model.json';target.parent.mkdir(parents=True,exist_ok=True);target.write_text(json.dumps(chosen))
        (cls.root/'models/active.json').write_text(json.dumps(dict(modelVersion=chosen['modelVersion'])))
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            cls.port = sock.getsockname()[1]
        cls.base = f'http://127.0.0.1:{cls.port}'
        cls.log = open(Path(cls.temp.name) / 'server.log', 'w')
        cls.process = subprocess.Popen([os.environ.get('ANALYZER_TEST_BINARY', str(ROOT / 'build/current/analyzer-server')), 'serve',
                                        '--root', str(cls.root), '--state', cls.temp.name,
                                        '--port', str(cls.port)], stdout=cls.log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
        for _ in range(200):
            try:
                cls.call('health')
                break
            except Exception:
                if cls.process.poll() is not None:
                    raise RuntimeError((Path(cls.temp.name) / 'server.log').read_text())
                time.sleep(.05)
        else:
            cls.tearDownClass()
            raise RuntimeError('Native test server failed to become ready')

    @classmethod
    def tearDownClass(cls):
        if cls.process.poll() is None:
            os.killpg(cls.process.pid, signal.SIGTERM)
            try:
                cls.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(cls.process.pid, signal.SIGKILL)
                cls.process.wait()
        cls.log.close()
        cls.temp.cleanup()

    @classmethod
    def call(cls, path, body=None, method=None, origin=None):
        headers = {'Content-Type': 'application/json'}
        if origin:
            headers['Origin'] = origin
        req = urllib.request.Request(cls.base + '/api/v1/' + path,
                                     data=None if body is None else json.dumps(body).encode(),
                                     headers=headers, method=method)
        with HTTP.open(req, timeout=10) as response:
            return json.load(response)





if __name__ == '__main__':
    unittest.main()
