"""Explicit isolated state copy; execution workers never open review databases."""
from pathlib import Path
import sqlite3
from arcaea.common import json_codec as json


def copy_isolated_state(source,target):
    source,target=Path(source).resolve(),Path(target).resolve()
    if target.exists() and target.stat().st_size:
        raise ValueError('Target state already exists; refusing to overwrite saved answers.')
    original=sqlite3.connect(source.as_uri()+'?mode=ro',uri=True)
    copied=sqlite3.connect(target)
    try:
        original.backup(copied)
        with copied:
            copied.execute("UPDATE jobs SET status='canceled',cancel_requested=1,progress=? WHERE status IN ('queued','running')",
                (json.dumps(dict(reason='Original jobs are not resumed in an isolated state copy')),))
            copied.execute('DELETE FROM artifacts')
    finally:
        copied.close();original.close()
