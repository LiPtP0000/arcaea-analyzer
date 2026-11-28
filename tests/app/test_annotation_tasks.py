"""Question counts, fold isolation, pause policy and repeat safety without training."""
from arcaea.common.paths import ROOT as PROJECT_ROOT
import copy
from collections import Counter
from arcaea.common import json_codec as json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = PROJECT_ROOT
sys.path.insert(0, str(ROOT / 'src'))
from arcaea.model.annotations import replenish, pair_key
from arcaea.model.folds import song_group
from arcaea.common.runtime import AXES


class QuestionReplenishmentTest(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory(dir=ROOT / 'runtime', prefix='questions-test-')
        self.addCleanup(self.folder.cleanup)
        cells = {}
        for i in range(4000):
            song = f'fixture-song-{i}'
            cell = (song_group(song), song_group(song, 3, 'inner'))
            if len(cells.setdefault(cell, [])) < 3:
                cells[cell].append(song)
            if len(cells) == 15 and all(len(v) == 3 for v in cells.values()):
                break
        self.sources = {}
        for cell, songs in sorted(cells.items()):
            for index, song in enumerate(songs):
                chart_id = song + ':future'
                path = Path(self.folder.name) / (chart_id + '.json')
                path.write_text(json.dumps(dict(durationMs=12000, startMs=0, binMs=100,
                    values=[[1,0,0,0,0,2,0,0,1,1,0,0]] * 120)))
                self.sources[chart_id] = dict(path=path, chart=dict(id=chart_id,
                    sha=str(index)*64, song_id=song, title='Same displayed title',
                    difficulty='future', metadata=json.dumps(dict(level='9+'))))

    def initial(self):
        return replenish(dict(targetPerAxis=4, excludeAxes=[]), self.sources)['tasks']

    def test_counts_paused_multi_distinct_pairs_and_idempotence(self):
        original = self.initial()
        request = dict(targetPerAxis=10, tasks=original, annotations=[dict(answer='unsure')])
        unchanged = copy.deepcopy(request)
        result = replenish(request, self.sources)
        self.assertEqual(len(result['tasks']), 42)
        self.assertEqual(request, unchanged)
        self.assertEqual(result['labelsGenerated'], 0)
        self.assertNotIn('multi', {t['axis'] for t in result['tasks']})
        combined = original + result['tasks']
        self.assertEqual(Counter(t['axis'] for t in combined), {a: 4 if a == 'multi' else 10 for a in AXES})
        for axis in AXES:
            pairs = [pair_key(t) for t in combined if t['axis'] == axis]
            self.assertEqual(len(pairs), len(set(pairs)))
        self.assertEqual(replenish(dict(targetPerAxis=10, tasks=combined), self.sources)['tasks'], [])

    def test_difficulty_and_no_song_leakage_or_official_dependency(self):
        request = dict(targetPerAxis=10, tasks=self.initial())
        first = replenish(request, self.sources)
        self.assertEqual(first, replenish(request, self.sources))
        for entry in self.sources.values():
            entry['chart']['official'] = 999
        self.assertEqual(first, replenish(request, self.sources))
        for task in first['tasks']:
            left, right = task['left'], task['right']
            self.assertEqual(left['difficulty'], 'future')
            self.assertEqual(left['level'], '9+')
            self.assertEqual(song_group(left['songId']), song_group(right['songId']))
            self.assertEqual(song_group(left['songId'], 3, 'inner'), song_group(right['songId'], 3, 'inner'))
            self.assertLess(left['startMs'], left['endMs'])
        for axis in set(AXES) - {'multi'}:
            tasks = [t for t in request['tasks'] + first['tasks'] if t['axis'] == axis]
            self.assertEqual({song_group(t['left']['songId']) for t in tasks}, set(range(5)))

    def test_invalid_target_and_insufficient_pairs_fail_without_mutating_input(self):
        for target in [0, 51, True, 10.5]:
            with self.assertRaises(ValueError):
                replenish(dict(targetPerAxis=target), self.sources)
        with self.assertRaises(ValueError):
            replenish(dict(targetPerAxis=10, excludeAxes=['typo']), self.sources)
        one = dict(list(self.sources.items())[:1])
        with self.assertRaises(ValueError):
            replenish(dict(targetPerAxis=10), one)


if __name__ == '__main__':
    unittest.main()
