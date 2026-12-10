"""Replay the selected preview pairs serially without refitting or rewriting inputs."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from arcaea.app.independent_frontend import read, selected_snapshot
from arcaea.app.pipeline import native
from arcaea.demands.independent import quality


def validate():
    snapshot = selected_snapshot(index_aff=False)
    records = []
    with TemporaryDirectory(prefix='arcaea-mode-replays-') as temporary:
        for cid, modes in snapshot.preview_inputs.items():
            counts = []
            for mode, row in modes.items():
                folder = Path(row['input'])
                source = native('judgment', folder/'chart.aff', work=Path(temporary))
                previous = read(folder/'source.json.gz')
                for key in ('objects', 'judgments', 'scoreCount', 'timeOriginMs'):
                    assert source[key] == previous[key], (cid, mode, key)
                checked = native('check', folder/'chart.aff', plan=read(folder/'execution.json.gz'), work=Path(temporary))
                assert quality({}, checked)['usable'], (cid, mode)
                assert snapshot.preview_point(cid, mode)['officialComparable'] == (mode == 'normal')
                counts.append(source['scoreCount'])
                records.append((cid, mode))
                print('PASS:', cid, mode, len(source['judgments']), 'judgments', flush=True)
            if modes['anomaly'].get('previewOnly'):
                assert counts[0] < counts[1], cid
            else:
                assert counts[0] == counts[1], cid
    print(f'PASS: {len(snapshot.preview_inputs)} pairs / {len(records)} native replays; no input or weight changes.')


if __name__ == '__main__':
    validate()
