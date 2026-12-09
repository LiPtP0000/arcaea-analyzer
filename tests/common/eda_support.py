"""Run tests with the requested candidate engine and isolated rule configuration."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine', required=True, type=Path)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command:
        parser.error('a test command is required after --')
    root = Path(__file__).resolve().parents[2]
    engine = args.engine.resolve(strict=True)
    source = Path(os.environ.get('ANALYZER_CONFIG', root/'config/app.json'))
    config = json.loads(source.read_text())
    for key in ('rules', 'data', 'corpusManifest', 'server', 'state'):
        if key in config:
            config[key] = str((root/config[key]).resolve())
    config['engine'] = str(engine)
    work = Path(os.environ.get('ANALYZER_WORK_DIR',
        root/'runs/architecture-audit-20261205/eda-refactor-run/G01/python'))
    work.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='test-config-', dir=work) as temporary:
        path = Path(temporary)/'app.json'
        path.write_text(json.dumps(config))
        env = dict(os.environ, ANALYZER_CONFIG=str(path), ANALYZER_WORK_DIR=str(work))
        return subprocess.run(command, env=env).returncode


if __name__ == '__main__':
    sys.exit(main())
