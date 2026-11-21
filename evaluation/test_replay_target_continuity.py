"""Focused checks for offline counterfactual predicates and scoring."""

from types import SimpleNamespace as NS

import pytest

from replay_target_continuity import Experiment, score_output


def candidate(track_id="1", **changes):
    return NS(**({"track_id": track_id, "bbox": [0, 0, 40, 100],
                  "clean_crop": True, "ambiguous_crop": False, "truncated_crop": False,
                  "motion_valid": True, "motion_error": 10., "motion_limit": 30.,
                  "appearance": .74, "auxiliary_similarity": .96, "feature": [1.],
                  "confidence": .9} | changes))


def experiment(current, *, status="UNCERTAIN", overlap=False, others=()):
    state = NS(tracker_id="1", status=status, last_seen_time=1.0)
    manager = NS(_state=state, _overlap_unresolved=overlap, _auxiliary_anchor=[1.],
                 _debug_candidates=[current, *others], min_appearance_similarity=.76,
                 min_auxiliary_similarity=.75, reacquisition_min_auxiliary_similarity=.90,
                 _pending_tracker_id="1", _pending_switch_count=1,
                 _pending_reacquisition_started=None, _history=[(.8, [0, 0, 50, 74])])
    ex = Experiment(manager)
    ex.begin(3, 1.08, [{"track_id": "1", "time_since_update": 0}], [current.bbox])
    return ex, manager


@pytest.mark.parametrize("change", [
    {"clean_crop": False}, {"ambiguous_crop": True}, {"truncated_crop": True},
    {"motion_valid": False}, {"motion_error": 31.}, {"track_id": "2"},
])
def test_continuation_refuses_unsafe_candidate(change):
    current = candidate(**change)
    ex, _ = experiment(current)
    assert not ex.continuation_dip(current)


def test_continuation_and_refresh_are_scoped():
    current = candidate()
    ex, _ = experiment(current)
    assert ex.continuation_dip(current)
    assert not experiment(current, status="LOST")[0].continuation_dip(current)
    assert not experiment(current, overlap=True)[0].continuation_dip(current)
    assert not experiment(current, others=(candidate("2", appearance=.8),))[0].continuation_dip(current)
    ex, _ = experiment(candidate(appearance=.9))
    assert ex.refresh_geometry(ex.manager._debug_candidates[0], 1.08) is False
    ex.raw_history[.8] = [0, 0, 40, 100]
    assert ex.refresh_geometry(ex.manager._debug_candidates[0], 1.08) is True
    ex.raw_history[.8] = [0, 0, 40, 125]
    assert ex.refresh_geometry(ex.manager._debug_candidates[0], 1.08) is False


def test_pending_holds_one_dip_and_expires_on_time_gap():
    current = candidate()
    ex, manager = experiment(current)
    ex.last_continuation_positive = (2, 1.03, "1")
    assert ex.hold_pending([current], 1.08)
    assert manager._pending_switch_count == 1
    assert not ex.hold_pending([current], 1.081)
    ex.begin(4, 1.201, [{"track_id": "1", "time_since_update": 0}], [current.bbox])
    assert manager._pending_switch_count == 0


def test_safety_requires_a_unique_fresh_id_and_exact_bbox():
    box = [0, 0, 40, 100]
    obs = {"track_id": "1", "bbox": box, "actor_label": "person_a", "time_since_update": 0}
    row = {"observations": [obs], "accepted_actor": None, "guard": {"after": {"bbox": None}}}
    state = NS(bbox=box, tracker_id="1")
    assert score_output(row, state)["outcome"] == "accepted_correct"
    assert score_output(row | {"observations": [obs, obs]}, state)["outcome"] == "accepted_unknown"
    assert score_output(row | {"observations": [obs | {"time_since_update": 1}]}, state)["outcome"] == "accepted_unknown"
    assert score_output(row, NS(bbox=[0, 0, 41, 100], tracker_id="1"))["outcome"] == "accepted_unknown"
    wrong = row | {"observations": [obs | {"actor_label": "person_b"}]}
    assert score_output(wrong, state)["outcome"] == "accepted_wrong"
    conflict = row | {"accepted_actor": "person_c", "guard": {"after": {"bbox": box}}}
    assert score_output(conflict, state)["outcome"] == "accepted_wrong"


def test_switch_disables_only_experimental_predicates_without_reset():
    dip = candidate()
    ex, manager = experiment(dip)
    ex.raw_history[.8] = dip.bbox
    ex.enabled = False
    assert not ex.allow_continuation(dip)
    assert not ex.refresh_geometry(dip, 1.08)
    assert manager._pending_switch_count == 1
    assert ex.raw_history[.8] == dip.bbox
    ex.enabled = True
    assert ex.allow_continuation(dip)
    assert ex.refresh_geometry(dip, 1.08)


@pytest.mark.parametrize(("live", "carried", "expected"), [
    (17, 18, "DIRECT"), (18, 0, "CARRY_OVER"),
    (0, 0, "CARRY_OVER"), (18, 18, "MIXED"),
])
def test_regression_attribution_uses_both_switch_directions(live, carried, expected):
    from diagnose_target_continuity_regressions import classify

    assert classify(18, 0, live, carried, lower_is_worse=True) == expected
    assert not classify(18, 19, live, carried, lower_is_worse=True)
