"""Framework checks use synthetic fixtures, never user labels or release models."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
from arcaea.common import json_codec as json
import os
from pathlib import Path
import sys
import tempfile
import unittest

os.environ['CUBLAS_WORKSPACE_CONFIG'] = ':4096:8'
for key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[key] = '1'
ROOT = PROJECT_ROOT
sys.path.insert(0, str(ROOT / 'src'))

import numpy as np
import torch
from arcaea.model.encoding import EVENT_DIM, Normalizer, collate, encode, song_group
from arcaea.model.networks import ARCHITECTURES, AspectModel
from arcaea.common.runtime import initialize


def fixture(length=40):
    return dict(format='arcaea-event-measurements/1', durationMs=length * 100,
                binMs=100, values=[[float(i % 3), 0, 0, 0, 0, 0, 0, 100, 0, 0, 0, 0]
                                  for i in range(length)],
                events=[dict(kind='tap', time=i * 100, end=i * 100, lane=i % 4 + 1,
                             noinput=False) for i in range(length)], groups=[])




if __name__ == '__main__':
    unittest.main()
