#!/usr/bin/env python3
"""Explicit minerU entrypoint for bounded native-backend jobs."""
from __future__ import annotations
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))

import argparse
from arcaea.common import json_codec as json
import os
from pathlib import Path

# Must be configured before importing CUDA or BLAS modules.
for key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[key] = '1'
os.environ.setdefault('CUBLAS_WORKSPACE_CONFIG', ':4096:8')
os.environ['PYTHONNOUSERSITE'] = '1'

from arcaea.common.runtime import atomic_json, environment


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('command', choices=('environment', 'pilot', 'train', 'compare', 'export'))
    parser.add_argument('--request', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    request = json.loads(args.request.read_text()) if args.request else {}
    if args.command == 'environment':
        result = environment(request.get('cuda', True))
    elif args.command == 'export':
        result = dict(format='arcaea-label-export/1', annotations=request.get('annotations', []),
                      tasks=request.get('tasks', []))
    elif args.command == 'train' and request.get('objective') == 'total-ablation':
        from arcaea.model.experiments import train
        result = train(request, args.output)
    elif args.command == 'train' and request.get('objective') == 'total-regression':
        from arcaea.model.total_training import train_total
        result = train_total(request, args.output)
    else:
        from arcaea.model.mechanism_training import pilot, train, compare
        if args.command == 'pilot':
            result = pilot(request)
        elif args.command == 'train':
            result = train(request, args.output)
        else:
            result = compare(request, args.output)
    atomic_json(args.output / 'result.json', result)
    print(json.dumps(dict(status=result.get('status', 'completed'), result=str(args.output / 'result.json'))), flush=True)


if __name__ == '__main__':
    main()
