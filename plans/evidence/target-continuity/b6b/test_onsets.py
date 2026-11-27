"""Unit tests for B6b P1 wrong-accept onset classification."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from onsets import classify_onset


def test_classify_onset_all_mechanisms():
    assert classify_onset("TrackingStatus.TRACKING", "4", "4", "accepted_continuation_or_reassociation", "accepted_continuation_or_reassociation") == "tracker_swap"
    assert classify_onset("TrackingStatus.UNCERTAIN", "4", "9", "accepted_continuation_or_reassociation", "pending_two_frame_confirmation") == "reassociation"
    assert classify_onset("TrackingStatus.LOST", None, "11", "reacquired_enrolled_identity", "pending_reacquisition_confirmation") == "reacquisition"
    assert classify_onset("TrackingStatus.UNCERTAIN", "4", "11", "reacquired_enrolled_identity", "no_candidate_passes_gates") == "coasting_spatial"
