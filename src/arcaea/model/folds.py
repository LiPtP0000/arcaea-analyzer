"""Stable song-level splits without importing neural runtimes."""
import hashlib


def song_group(song: str, folds=5, salt='outer') -> int:
    return int(hashlib.sha256((salt + ':' + song).encode()).hexdigest()[:16], 16) % folds

