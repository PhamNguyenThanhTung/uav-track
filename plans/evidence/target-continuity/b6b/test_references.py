"""Unit tests for B6b P2 reference write tracking."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from references import TrackedDeque


def test_tracked_deque_records_all_appends_and_respects_maxlen():
    events = []
    q = TrackedDeque(maxlen=2, on_append=events.append)
    q.append(1)
    q.append(2)
    q.append(3)
    assert list(q) == [2, 3]
    assert events == [1, 2, 3]
