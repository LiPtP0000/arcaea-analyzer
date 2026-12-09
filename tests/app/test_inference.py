"""Exercise persistent inference with synthetic weights, never a release model."""
import hashlib
from arcaea.common import json_codec as json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import tempfile
import time
import unittest

from tests.common.neural_support import fixture,ROOT
from arcaea.model.encoding import FEATURE_VERSION,Normalizer,encode
from arcaea.model.networks import AspectModel
from arcaea.common.runtime import AXES,DEFINITION_VERSION,atomic_json,digest,initialize
import torch


class InferenceTest(unittest.TestCase):
    def test_persistent_socket_and_manifest_dependencies(self):
        initialize()
        # AF_UNIX has a short pathname limit; nested test workspaces must work too.
        with tempfile.TemporaryDirectory(prefix='arcaea-infer-') as folder:
            state=Path(folder);candidate=state/'jobs/synthetic';candidate.mkdir(parents=True)
            artifact=state/'artifacts/synthetic.json';record=fixture();record['coreHash']='fixture-core'
            atomic_json(artifact,record);encoded=encode(record)
            model=AspectModel('hybrid',len(encoded['summary']),12,73,16,.1)
            weights=candidate/'weights.pt';torch.save(model.state_dict(),weights)
            manifest=dict(format='arcaea-aspect-candidate/1',featureVersion=FEATURE_VERSION,definitionVersion=DEFINITION_VERSION,
                          architecture=model.spec,normalizer=Normalizer().fit([encoded]).state,weights='weights.pt',weightsSha256=digest(weights),
                          measurementCoreHash='fixture-core',encoderSemantics=FEATURE_VERSION,
                          axes=list(AXES),scaleCalibrated=False,publicationEligible=False)
            manifest_path=candidate/'manifest.json';atomic_json(manifest_path,manifest)
            with (state/'server.log').open('w') as log:
                process=subprocess.Popen([str(ROOT/'src/arcaea/app/python.sh'),str(ROOT/'src/arcaea/app/inference.py'),'--state','.','--device','cpu'],cwd=state,stdout=log,stderr=log,start_new_session=True)
                try:
                    def call(payload):
                        with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as connection:
                            connection.settimeout(10)
                            # Resolve the long test directory through a short Linux
                            # directory descriptor without relocating its artifacts.
                            directory=os.open(state,os.O_RDONLY|os.O_DIRECTORY)
                            try:connection.connect(f'/proc/self/fd/{directory}/inference.sock')
                            finally:os.close(directory)
                            data=json.dumps(payload).encode();connection.sendall(struct.pack('!I',len(data))+data)
                            def receive(size):
                                data=b''
                                while len(data)<size:
                                    part=connection.recv(size-len(data))
                                    if not part:raise RuntimeError('Truncated inference response')
                                    data+=part
                                return data
                            return json.loads(receive(struct.unpack('!I',receive(4))[0]))
                    deadline=time.monotonic()+5
                    while True:
                        if process.poll() is not None:raise RuntimeError((state/'server.log').read_text())
                        try:
                            health=call(dict(command='health'));break
                        except (FileNotFoundError,ConnectionRefusedError):
                            if time.monotonic()>=deadline:raise TimeoutError('Inference socket did not become ready')
                            time.sleep(.025)
                    self.assertEqual(health['loadedModels'],0)
                    request=dict(manifest=str(manifest_path),artifacts=[str(artifact)])
                    first=call(request);second=call(request)
                    self.assertEqual(first['rawOutputs'],second['rawOutputs']);self.assertEqual(len(first['rawOutputs'][0]),8)
                    self.assertFalse(first['publicationEligible']);self.assertEqual(call(dict(command='health'))['loadedModels'],1)
                    record['coreHash']='changed';atomic_json(artifact,record)
                    self.assertEqual(call(request)['rawOutputs'],first['rawOutputs'])
                    manifest['weightsSha256']='0'*64;atomic_json(manifest_path,manifest)
                    self.assertEqual(call(request)['rawOutputs'],first['rawOutputs'])
                    self.assertEqual((state/'inference.sock').stat().st_mode&0o777,0o600)
                finally:
                    if process.poll() is None:
                        os.killpg(process.pid,signal.SIGTERM)
                        try:process.wait(timeout=5)
                        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
            self.assertFalse((state/'inference.sock').exists())


if __name__=='__main__':unittest.main()
