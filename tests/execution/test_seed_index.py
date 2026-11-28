import copy
import gzip
import json
from pathlib import Path
import sqlite3
import tempfile
import unittest
from unittest.mock import patch

from arcaea.execution.seed_index import load_index, rebuild, write_index
from arcaea.execution import corpus_runner as runner


def plan(issues=0, ambiguities=0):
    return dict(format='execution-plan/2', contacts=[dict(id='contact', finger='L.index')],
                report=dict(status='valid' if not issues else 'unresolved',
                            issues=[dict(rule='E001') for _ in range(issues)],
                            timelineAudit=dict(ambiguities=[dict(kind='priority') for _ in range(ambiguities)])),
                fingerPolicy=dict(accepted=not issues, fingerScopeSupported=True))


def write_gzip(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(path, 'wt') as stream:
        json.dump(value, stream)


class SeedIndexTest(unittest.TestCase):
    def test_run_local_registry_restores_relocated_manifest_reference(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'data').mkdir()
            (root / 'data/corpus.json').write_text('[{"id":"song:future"}]')
            folder = root / 'runs/local/artifacts'
            folder.mkdir(parents=True)
            actual = root / 'runs/retained/cache/execution/key.json.gz'
            write_gzip(actual, plan())
            db = sqlite3.connect(folder / 'index.sqlite3')
            db.executescript('CREATE TABLE artifacts(key TEXT,stage TEXT,path TEXT,dependencies TEXT);'
                             'CREATE TABLE run_items(run_id TEXT,result TEXT);')
            db.execute('INSERT INTO artifacts VALUES (?,?,?,?)', ('key', 'execution', str(actual), '["judge"]'))
            db.commit()
            db.close()
            row = dict(id='song:future', artifacts=dict(judgment='judge', execution='key'))
            (folder.parent / 'manifest.json').write_text(json.dumps(dict(dataDirectory=str(folder), rows=[row])))
            index = rebuild(root)
            write_index(root, index)
            self.assertEqual(load_index(root)['song:future'][0][1], actual)
            self.assertEqual(index['counts']['relocatedReferences'], 1)
            self.assertEqual(index['counts']['missingPaths'], 0)
            self.assertEqual(index['counts']['unattributedArtifacts'], 0)

    def test_recovers_named_history_manifests_and_unattached_cache_dependencies(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'data').mkdir()
            (root / 'data/corpus.json').write_text(json.dumps([dict(id='song:future'), dict(id='other:future')]))
            old = root / 'runs/goal-b-react8/song--future.json.gz'
            write_gzip(old, plan())
            cache = root / 'data/cache/execution'
            write_gzip(cache / 'seed.json.gz', plan(4))
            write_gzip(cache / 'orphan.json.gz', plan(2))
            write_gzip(cache / 'grandchild.json.gz', plan(1))
            db = sqlite3.connect(root / 'data/index.sqlite3')
            db.executescript('CREATE TABLE artifacts(key TEXT,stage TEXT,path TEXT,dependencies TEXT);'
                             'CREATE TABLE run_items(run_id TEXT,result TEXT);')
            for key, dependency in [('grandchild', 'orphan'), ('orphan', 'seed'), ('seed', 'judge')]:
                db.execute('INSERT INTO artifacts VALUES (?,?,?,?)',
                           (key, 'execution', str(cache / f'{key}.json.gz'), json.dumps([dependency])))
            row = dict(id='song:future', status='unresolved', artifacts=dict(judgment='judge', execution='seed'))
            db.execute('INSERT INTO run_items VALUES (?,?)', ('old-run', json.dumps(row)))
            db.commit()
            db.close()
            manifest = root / 'runs/baseline/manifest.json'
            manifest.parent.mkdir(parents=True)
            manifest.write_text(json.dumps(dict(rows=[row])))
            index = rebuild(root)
            write_index(root, index)
            restored = load_index(root)
            self.assertEqual(restored['song:future'][0][1], old)
            self.assertEqual({p.name for _, p in restored['song:future']},
                             {'song--future.json.gz', 'seed.json.gz', 'orphan.json.gz', 'grandchild.json.gz'})
            self.assertEqual(restored['other:future'], [])
            self.assertEqual(index['counts']['readErrors'], 0)
            (cache / 'orphan.json.gz').unlink()
            self.assertNotIn('orphan.json.gz', [p.name for _, p in load_index(root)['song:future']])

    def test_history_is_independently_checked_and_recovers_before_search(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            (out / 'plans').mkdir()
            (out / 'judgment').mkdir()
            source = out / 'old/song--future.json.gz'
            write_gzip(source, plan())
            seed_index = {'song:future': [('old-round', source)]}
            with patch.object(runner, 'run_engine', return_value=(0, b'{}', b'', 0)) as native, \
                 patch.object(runner, 'verify_check', side_effect=lambda aff, p: (copy.deepcopy(p), '')) as check:
                result = runner.process_chart(dict(id='song:future', path='chart.aff'), out, seed_index)
            self.assertTrue(result['valid'])
            self.assertEqual(result['via'], 'fallback_check:old-round')
            self.assertEqual(check.call_count, 1)
            self.assertEqual([call.args[0][0] for call in native.call_args_list], ['judgment'])

    def test_resume_keeps_better_unresolved_incumbent(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            target = out / 'plans/song--future.json.gz'
            write_gzip(target, plan(1))
            (out / 'judgment').mkdir()
            def native(args, **kwargs):
                return (0, b'{}' if args[0] == 'judgment' else json.dumps(plan(5)).encode(), b'', 0)
            with patch.object(runner, 'run_engine', side_effect=native), \
                 patch.object(runner, 'call_with_plan', return_value=(2, b'', b'failed', 0)), \
                 patch.object(runner, 'verify_check', side_effect=lambda aff, p: (copy.deepcopy(p), '')):
                result = runner.process_chart(dict(id='song:future', path='chart.aff'), out, {})
            self.assertFalse(result['valid'])
            self.assertEqual(result['issues'], 1)
            self.assertEqual(len(runner.read_plan(target)['report']['issues']), 1)

    def test_saved_valid_claim_is_not_accepted_without_current_check(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            (out / 'plans').mkdir()
            (out / 'judgment').mkdir()
            source = out / 'old/song--future.json.gz'
            write_gzip(source, plan())
            with patch.object(runner, 'run_engine', side_effect=[(0, b'{}', b'', 0), (2, b'', b'failed', 0)]), \
                 patch.object(runner, 'call_with_plan', return_value=(2, b'', b'failed', 0)), \
                 patch.object(runner, 'verify_check', return_value=(plan(2), '')):
                result = runner.process_chart(dict(id='song:future', path='chart.aff'), out,
                                              {'song:future': [('stale', source)]})
            self.assertFalse(result['valid'])
            self.assertEqual(result['issues'], 2)
