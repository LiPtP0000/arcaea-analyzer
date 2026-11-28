"""Shared, bounded minerU runtime; importing this module does not initialize CUDA."""
from __future__ import annotations
from arcaea.common.paths import ROOT as PROJECT_ROOT

import hashlib
import importlib.metadata
from arcaea.common import json_codec as json
import os
from pathlib import Path
import sys

PYTHON = Path('/home/liptp/miniconda3/envs/minerU/bin/python')
AXES = ('burst', 'endurance', 'aim', 'arc', 'rhythm', 'coordination', 'multi', 'reading')
DEFINITION_VERSION = 'objective-demands/1'


def guard_resources():
    info = {}
    for line in Path('/proc/meminfo').read_text().splitlines():
        key, value = line.split(':', 1)
        info[key] = int(value.strip().split()[0]) * 1024
    quota, available = info['MemTotal'], info['MemAvailable']
    for line in Path('/proc/self/cgroup').read_text().splitlines():
        if line.startswith('0::'):
            group = Path('/sys/fs/cgroup') / line[4:]
            for parent in (group, *group.parents):
                if not parent.is_relative_to('/sys/fs/cgroup'):
                    break
                maximum, current = parent / 'memory.max', parent / 'memory.current'
                if maximum.exists() and current.exists():
                    text = maximum.read_text().strip()
                    if text != 'max':
                        cap, used = int(text), int(current.read_text())
                        quota, available = min(quota, cap), min(available, cap - used)
    if available < max(2 * 1024 ** 3, int(quota * .15)):
        raise RuntimeError('WSL resource guard: insufficient available memory')
    if info.get('SwapTotal', 0) and info['SwapTotal'] - info.get('SwapFree', 0) >= .9 * info['SwapTotal']:
        raise RuntimeError('WSL resource guard: swap is at least 90% used')
    return dict(quotaBytes=quota,availableBytes=available,reserveBytes=max(2*1024**3,int(quota*.15)))


def atomic_json(path: Path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + f'.{os.getpid()}.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2) + '\n')
    temporary.replace(path)


def digest(path: Path) -> str:
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            result.update(chunk)
    return result.hexdigest()


def initialize(seed=17, device='cpu'):
    # Environment variables are set before importing numpy/torch by entrypoints.
    if not Path(sys.executable).samefile(PYTHON):
        raise RuntimeError(f'Use the configured minerU interpreter: {PYTHON}')
    guard_resources()
    import random
    import numpy as np
    import torch
    expected = json.loads((PROJECT_ROOT / 'config/environment.json').read_text())
    actual = dict(python=sys.version.split()[0], torch=torch.__version__, numpy=np.__version__)
    import scipy
    actual['scipy'] = scipy.__version__
    for key, value in actual.items():
        if value != expected[key]:
            raise RuntimeError(f'minerU {key} changed: expected {expected[key]}, found {value}; review the environment lock before running')
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    torch.set_num_threads(1)
    if not getattr(initialize, '_initialized', False):
        torch.set_num_interop_threads(1)
        initialize._initialized = True
    if device == 'cuda':
        if not torch.cuda.is_available():
            raise RuntimeError('CUDA requested but unavailable; refusing silent CPU fallback')
        torch.cuda.manual_seed_all(seed)
        # Actual batch size still needs profiling; do not consume other sessions' VRAM.
        free, total = torch.cuda.mem_get_info()
        if free < 1024 ** 3:
            raise RuntimeError('Less than 1 GiB free GPU memory')
        torch.cuda.set_per_process_memory_fraction(min(.5, (free - 512 * 1024 ** 2) / total))
    elif device != 'cpu':
        raise ValueError('device must be cpu or cuda')
    torch.backends.cudnn.benchmark = False
    torch.use_deterministic_algorithms(True)
    return torch.device(device)


def environment(check_cuda=True):
    import torch
    import numpy as np
    from scipy.optimize import minimize
    initialize(device='cuda' if check_cuda else 'cpu')
    versions = {}
    for name in ('torch', 'numpy', 'scipy', 'typing_extensions', 'tabm', 'rtdl_num_embeddings'):
        try:
            versions[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            versions[name] = None
    versions.update({d.metadata['Name']: d.version for d in importlib.metadata.distributions()
                     if d.metadata.get('Name', '').lower().startswith('nvidia-')})
    result = minimize(lambda x: ((x[0] - 2) ** 2, np.array([2 * (x[0] - 2)])),
                      np.array([0.]), jac=True, method='L-BFGS-B')
    if not result.success:
        raise RuntimeError('SciPy optimizer smoke check failed')
    report = dict(format='arcaea-python-environment/1', executable=sys.executable,
                  python=sys.version.split()[0], packages=versions, cudaBuild=torch.version.cuda,
                  cudnnRuntime=torch.backends.cudnn.version(), numpyScipy='passed',
                  cudaAvailable=torch.cuda.is_available(), pid=os.getpid())
    if check_cuda:
        model = torch.nn.Sequential(torch.nn.Conv1d(8, 16, 3, padding=1), torch.nn.GELU(),
                                    torch.nn.AdaptiveAvgPool1d(1), torch.nn.Flatten(),
                                    torch.nn.Linear(16, 8)).cuda()
        optimizer = torch.optim.AdamW(model.parameters())
        loss = model(torch.randn(2, 8, 64, device='cuda')).square().mean()
        loss.backward()
        optimizer.step()
        if not torch.isfinite(loss).item():
            raise RuntimeError('CUDA training produced nonfinite values')
        layer = torch.nn.TransformerEncoderLayer(32, 4, 64, dropout=0, batch_first=True).cuda()
        output = layer(torch.randn(2, 16, 32, device='cuda'))
        output.square().mean().backward()
        if not all(p.grad is not None and torch.isfinite(p.grad).all().item()
                   for p in layer.parameters()):
            raise RuntimeError('CUDA attention gradient check failed')
        torch.cuda.synchronize()
        report.update(gpu=torch.cuda.get_device_name(0), capability=torch.cuda.get_device_capability(0),
                      convTraining='passed', attentionTraining='passed',
                      peakAllocatedBytes=torch.cuda.max_memory_allocated())
    return report
