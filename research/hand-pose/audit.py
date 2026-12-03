"""Offline hand-pose audit of a saved plan; uses no solver or official score.

Example (a small interval, caller-supplied profile):
  PYTHONPATH=src python research/hand-pose/audit.py --plan PLAN.json.gz \
    --profile research/hand-pose/synthetic-profile.json --start-ms 0 --end-ms 1000
The bundled profile is a synthetic mechanics fixture, not human calibration.
"""
import argparse
import gzip
import json
from pathlib import Path

from arcaea.execution.hand_pose import PoseProfile, observation_frames, optimize_hand


def read_json(path):
    opener = gzip.open if path.suffix == '.gz' else open
    with opener(path, 'rb') as stream:
        data = stream.read(32*1024*1024+1)
    if len(data) > 32*1024*1024:
        raise ValueError('Input exceeds the 32 MiB decompressed audit limit')
    return json.loads(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', required=True, type=Path)
    parser.add_argument('--profile', required=True, type=Path)
    parser.add_argument('--start-ms', required=True, type=float)
    parser.add_argument('--end-ms', required=True, type=float)
    parser.add_argument('--maximum-frames', type=int, default=128)
    parser.add_argument('--state-limit', type=int, default=16)
    parser.add_argument('--exit-limit', type=int, default=4)
    parser.add_argument('--maximum-transitions', type=int, default=50000)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    profile = PoseProfile.from_dict(read_json(args.profile))
    frames = observation_frames(read_json(args.plan), args.start_ms, args.end_ms,
                                maximum_frames=args.maximum_frames)
    result = dict(format='hand-pose-research-audit/1', inputPlan=str(args.plan),
                  parameterFile=str(args.profile), frameCount=len(frames),
                  modeAtFrames=[dict(timeMs=f['timeMs'], mode='multi-finger' if any(
                      name not in ('L.index', 'R.index') for name in f['points']) else 'two-index') for f in frames],
                  hands={hand: optimize_hand(frames, hand, profile, state_limit=args.state_limit,
                                             exit_limit=args.exit_limit, maximum_transitions=args.maximum_transitions)
                         for hand in ('L', 'R')},
                  officialScoreChanged=False, nativeAdmissionChanged=False,
                  physicalValidityEstablished=False, compositionCertified=False)
    output = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False)+'\n'
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(output)
    else:
        print(output, end='')
    return 0


if __name__ == '__main__':raise SystemExit(main())
