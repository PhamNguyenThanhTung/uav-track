"""Regression checks for the offline provisional-output experiment."""

from types import SimpleNamespace as NS

import numpy as np
import pytest

from replay_output_only_continuation import provisional, state_fingerprints


def make_candidate(**changes):
    return NS(**({"track_id": "1", "bbox": [0, 0, 40, 100], "feature": np.array([1.], dtype=np.float32),
                  "clean_crop": True, "ambiguous_crop": False, "truncated_crop": False,
                  "motion_valid": True, "motion_limit": 25., "motion_error": 10.,
                  "appearance": .73, "auxiliary_similarity": .8} | changes))


def make_manager(candidate, *, reason="no_candidate_passes_gates", status="UNCERTAIN",
                 overlap=False, fresh=("1",), others=()):
    return NS(_state=NS(bbox=None, last_seen_time=1., tracker_id="1"), _t2b=NS(fresh=set(fresh)),
              last_debug={"reason": reason, "before": {"status": status, "tracker_id": "1",
                                                        "overlap_unresolved": overlap}},
              _overlap_unresolved=overlap, _debug_candidates=[candidate, *others],
              min_appearance_similarity=.76, min_auxiliary_similarity=.75,
              _history=[(1., [0,0,40,100])], _references=[np.array([1.], dtype=np.float32)])


def test_proposal_copies_bbox_and_keeps_guard_state_identical():
    candidate = make_candidate()
    manager = make_manager(candidate)
    before = state_fingerprints(manager)
    assert provisional(manager) == ("1", (0,0,40,100))
    assert state_fingerprints(manager) == before
    assert manager._state.bbox is None
    manager._state.last_seen_time += .01
    assert [k for k,v in state_fingerprints(manager).items() if v != before[k]] == ["_state.last_seen_time"]


@pytest.mark.parametrize("change", [
    {"track_id":"2"}, {"clean_crop":False}, {"ambiguous_crop":True}, {"truncated_crop":True},
    {"motion_valid":False}, {"motion_error":26.}, {"motion_limit":float("inf")},
    {"appearance":.76}, {"appearance":-1.}, {"auxiliary_similarity":.74}, {"feature":None},
])
def test_proposal_requires_appearance_only_rejection(change):
    assert provisional(make_manager(make_candidate(**change))) is None


@pytest.mark.parametrize("change", [
    {"status":"LOST"}, {"reason":"reacquisition_gates"}, {"reason":"pending_two_frame_confirmation"},
    {"overlap":True}, {"fresh":()}, {"others":(make_candidate(track_id="2",appearance=.8),)},
])
def test_proposal_rejects_non_continuation_and_competing_evidence(change):
    assert provisional(make_manager(make_candidate(),**change)) is None
