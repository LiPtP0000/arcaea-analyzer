#!/usr/bin/env python3
"""Persistent local inference over a Unix socket; weights never load per chart."""
from __future__ import annotations
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))

import argparse
from collections import OrderedDict
from arcaea.common import json_codec as json
import os
from pathlib import Path
import socketserver
import signal
import struct
import time

for key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[key] = '1'
os.environ.setdefault('CUBLAS_WORKSPACE_CONFIG', ':4096:8')

from arcaea.common.runtime import AXES, DEFINITION_VERSION, digest, initialize


class Runtime:
    def __init__(self, state, device):
        self.state = state.resolve()
        self.device = initialize(device=device)
        self.models = {}
        self.total_inputs = OrderedDict()
        self.total_input_bytes = 0
        self.total_input_limit = 32
        self.total_input_bytes_limit = 32 * 1024 * 1024

    def predict(self, request):
        if request.get('command') == 'health':
            import torch
            return dict(status='ok', python=os.sys.executable, torch=torch.__version__,
                        device=str(self.device), loadedModels=len(self.models))
        from arcaea.model.encoding import FEATURE_VERSION, Normalizer, collate, encode
        from arcaea.model.networks import AspectModel
        import torch
        manifest_path = Path(request['manifest']).resolve()
        if not manifest_path.is_relative_to(self.state / 'jobs'):
            raise ValueError('Manifest is outside managed candidate storage')
        manifest_sha = digest(manifest_path)
        header = json.loads(manifest_path.read_text())
        if header.get('format') == 'arcaea-total-candidate/1':
            from arcaea.model.total_inference import TotalPredictor
            from arcaea.model.total_encoding import tensors
            cache_key='total:'+manifest_sha
            if cache_key not in self.models:
                if len(self.models)>=2:self.models.pop(next(iter(self.models)))
                self.models[cache_key]=TotalPredictor(manifest_path,self.device)
            inputs=request.get('inputs',[])
            if not 1<=len(inputs)<=8:raise ValueError('Total batch must contain 1..8 charts')
            encoded=[]
            for item in inputs:
                paths=[]
                for name in ('eventArtifact','physicalArtifact'):
                    path=Path(item[name]).resolve()
                    if not path.is_relative_to(self.state/'artifacts') or path.stat().st_size>16*1024*1024:raise ValueError('Unsafe total input artifact')
                    paths.append(path)
                input_key=(digest(paths[0]),digest(paths[1]),header.get('modelSourceSemantics','total-proposal/1'),header['measurementCoreHash'])
                if input_key in self.total_inputs:
                    value,_=self.total_inputs[input_key];self.total_inputs.move_to_end(input_key)
                else:
                    event,physical=(json.loads(path.read_text()) for path in paths)
                    value=tensors(event,physical);size=sum(array.nbytes for array in value.values())
                    if size<=self.total_input_bytes_limit:
                        while self.total_inputs and (len(self.total_inputs)>=self.total_input_limit or self.total_input_bytes+size>self.total_input_bytes_limit):
                            _,(_,removed)=self.total_inputs.popitem(last=False);self.total_input_bytes-=removed
                        self.total_inputs[input_key]=(value,size);self.total_input_bytes+=size
                encoded.append(value)
            return dict(status='candidate',modelRole='total-difficulty',predictedConstants=self.models[cache_key].predict_tensors(encoded),publicationEligible=False,manifestSha256=manifest_sha)
        if manifest_sha not in self.models:
            manifest = header
            if manifest.get('format') != 'arcaea-aspect-candidate/1' or manifest.get('definitionVersion') != DEFINITION_VERSION or manifest.get('featureVersion') != FEATURE_VERSION:
                raise ValueError('Incompatible model/definition/input version')
            weights = (manifest_path.parent / manifest['weights']).resolve()
            if not weights.is_relative_to(manifest_path.parent):
                raise ValueError('Weights escaped candidate directory')
            model = AspectModel(**manifest['architecture']).to(self.device)
            model.load_state_dict(torch.load(weights, map_location=self.device, weights_only=True))
            model.eval()
            normalizer = Normalizer()
            normalizer.state = manifest['normalizer']
            # Bounded resident cache; no unbounded GPU model accumulation.
            if len(self.models) >= 2:
                self.models.pop(next(iter(self.models)))
            self.models[manifest_sha] = model, normalizer, manifest
        model, normalizer, manifest = self.models[manifest_sha]
        paths = request.get('artifacts', [])
        if not 1 <= len(paths) <= 8:
            raise ValueError('Batch must contain 1..8 artifacts')
        encoded = []
        for name in paths:
            path = Path(name).resolve()
            if not path.is_relative_to(self.state / 'artifacts') or path.stat().st_size > 16 * 1024 * 1024:
                raise ValueError('Invalid artifact path/size')
            artifact = json.loads(path.read_text())
            encoded.append(encode(artifact))
        with torch.inference_mode():
            scores = model(collate(encoded, normalizer, self.device)).cpu().tolist()
        return dict(status='candidate', axes=list(AXES), rawOutputs=scores,
                    scaleCalibrated=manifest['scaleCalibrated'], publicationEligible=False,
                    manifestSha256=manifest_sha)


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        self.connection.settimeout(30)
        header = self.rfile.read(4)
        if len(header) != 4:
            return
        size = struct.unpack('!I', header)[0]
        if not 0 < size <= 65536:
            return
        payload = self.rfile.read(size)
        try:
            if len(payload) != size:
                raise ValueError('Truncated request')
            result = self.server.runtime.predict(json.loads(payload))
        except Exception as exc:
            result = dict(error=str(exc))
        encoded = json.dumps(result, allow_nan=False).encode()
        self.wfile.write(struct.pack('!I', len(encoded)) + encoded)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--state', type=Path, required=True)
    parser.add_argument('--device', choices=('cpu', 'cuda'), default='cpu')
    args = parser.parse_args()
    args.state.mkdir(parents=True, exist_ok=True)
    path = args.state / 'inference.sock'
    # A live socket is never silently replaced.
    if path.exists():
        raise RuntimeError(f'Socket already exists: {path}; stop/check its owner before restart')
    runtime = Runtime(args.state, args.device)
    def terminate(_signum, _frame):
        raise SystemExit(0)
    signal.signal(signal.SIGTERM, terminate)
    try:
        with socketserver.UnixStreamServer(str(path), Handler) as server:
            os.chmod(path, 0o600)
            server.runtime = runtime
            server.serve_forever(poll_interval=.2)
    finally:
        path.unlink(missing_ok=True)


if __name__ == '__main__':
    main()
