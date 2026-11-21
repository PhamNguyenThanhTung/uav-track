import struct
import pytest
from profile_perception_pipeline import (
    calculate_display_metrics,
    cdr_stamp,
    discover_perception_pid,
    frame_metrics,
    percentiles,
)


def test_cdr_stamp_keeps_exact_nanoseconds_and_endianness():
    for order, flag in [('<',1),('>',0)]:
        assert cdr_stamp(bytes([0,flag,0,0])+struct.pack(order+'iI',104,987654321))==104_987_654_321
    with pytest.raises(ValueError):cdr_stamp(b'bad')


def test_performance_clock_domains_are_never_subtracted():
    row=dict(source_stamp_ns=100_000_000_000,receive_source_clock_ns=100_020_000_000,
             guard_decision_source_clock_ns=100_110_000_000,
             rmw_published_wall_ns=1_790_000_000_000_000_000,
             rmw_received_wall_ns=1_790_000_000_005_000_000,
             callback_wall_ns=1_790_000_000_009_000_000)
    measured=frame_metrics(row)
    assert measured['receive_age_source_ms']==20
    assert measured['decision_age_source_ms']==110
    assert measured['dds_transport_ms']==5
    assert measured['queue_wait_wall_ms']==4
    assert frame_metrics({'source_stamp_ns':100})['queue_wait_wall_ms'] is None
    assert percentiles([1,3,None,float('nan')])==dict(n=2,p50=2.,p95=2.9,max=3.)


def test_calculate_display_metrics_joins_stamps_and_computes_gaps():
    streams = {
        'paint': [(10.1, 100_000_000_000), (10.2, 100_033_333_333)],
        'source': [(10.0, 100_000_000_000), (10.033, 100_033_333_333)],
        'ros_camera_observer': [(10.005, 100_000_000_000), (10.038, 100_033_333_333)],
        'display_delivery': [(10.08, 100_000_000_000), (10.18, 100_033_333_333)],
        'gz_clock': [(10.0, 100_000_000_000), (10.15, 100_150_000_000), (10.25, 100_250_000_000)],
    }
    source_interior = {100_000_000_000, 100_033_333_333, 100_066_666_666}
    metrics = calculate_display_metrics(streams, source_interior)

    assert metrics['painted_frames'] == 2
    assert metrics['unique_painted_stamps'] == 2
    assert metrics['paint_gap_ms']['n'] == 1
    assert abs(metrics['paint_gap_ms']['p50'] - 100.0) < 1e-4
    assert metrics['observation_to_paint_ms']['n'] == 2
    assert abs(metrics['observation_to_paint_ms']['p50'] - 133.5) < 1.0
    assert metrics['ros_observation_to_paint_ms']['n'] == 2
    assert abs(metrics['ros_observation_to_paint_ms']['p50'] - 128.5) < 1.0
    assert metrics['delivery_to_paint_ms']['n'] == 2
    assert abs(metrics['delivery_to_paint_ms']['p50'] - 20.0) < 1e-4
    assert abs(metrics['paint_coverage'] - (2 / 3)) < 1e-4
    assert metrics['real_time_factor'] is not None
    assert abs(metrics['real_time_factor'] - 1.0) < 1e-4


def test_calculate_display_metrics_duplicate_stamps_where_later_duplicate_follows_paint():
    stamp = 100_000_000_000
    # Causal events at t <= 10.10, duplicate events follow paint at t >= 10.30
    streams = {
        'paint': [(10.10, stamp)],
        'source': [(10.00, stamp), (10.30, stamp)],
        'ros_camera_observer': [(10.01, stamp), (10.31, stamp)],
        'display_delivery': [(10.05, stamp), (10.35, stamp)],
    }
    metrics = calculate_display_metrics(streams, {stamp})
    # Causal observations at or before paint must be matched
    assert metrics['observation_to_paint_ms']['n'] == 1
    assert abs(metrics['observation_to_paint_ms']['p50'] - 100.0) < 1e-4
    assert metrics['ros_observation_to_paint_ms']['n'] == 1
    assert abs(metrics['ros_observation_to_paint_ms']['p50'] - 90.0) < 1e-4
    assert metrics['delivery_to_paint_ms']['n'] == 1
    assert abs(metrics['delivery_to_paint_ms']['p50'] - 50.0) < 1e-4

    # If only a non-causal event follows paint (no causal observation at or before paint)
    non_causal_streams = {
        'paint': [(10.10, stamp)],
        'source': [(10.30, stamp)],
        'ros_camera_observer': [(10.31, stamp)],
        'display_delivery': [(10.35, stamp)],
    }
    nc_metrics = calculate_display_metrics(non_causal_streams, {stamp})
    assert nc_metrics['observation_to_paint_ms']['n'] == 0
    assert nc_metrics['ros_observation_to_paint_ms']['n'] == 0
    assert nc_metrics['delivery_to_paint_ms']['n'] == 0


def test_calculate_display_metrics_stale_source_clock_data_and_negative_ages():
    stamp = 100_000_000_000
    # Negative age: clock simulation time earlier than source stamp
    neg_age_streams = {
        'paint': [(10.10, stamp)],
        'clock': [(10.09, 99_000_000_000)],  # sim time 99s < 100s stamp -> negative age
    }
    neg_metrics = calculate_display_metrics(neg_age_streams, {stamp})
    assert neg_metrics['paint_source_clock_age_ms']['n'] == 0

    # Stale clock data: clock monotonic arrival time is older than max_clock_staleness
    stale_clock_streams = {
        'paint': [(20.00, stamp)],
        'clock': [(10.00, 100_050_000_000)],  # monotonic delay is 10s (> 1.0s)
    }
    stale_metrics = calculate_display_metrics(stale_clock_streams, {stamp}, max_clock_staleness=1.0)
    assert stale_metrics['paint_source_clock_age_ms']['n'] == 0

    # Valid causal fresh clock sample
    valid_streams = {
        'paint': [(10.10, stamp)],
        'clock': [(10.09, 100_050_000_000)],  # fresh (0.01s delay) and positive age (50ms)
    }
    valid_metrics = calculate_display_metrics(valid_streams, {stamp})
    assert valid_metrics['paint_source_clock_age_ms']['n'] == 1
    assert abs(valid_metrics['paint_source_clock_age_ms']['p50'] - 50.0) < 1e-4


def test_calculate_display_metrics_headless_coverage():
    # Headless capture with no viewer or display observer disabled: paint stream is empty
    streams = {
        'source': [(10.0, 100_000_000_000), (10.033, 100_033_333_333)],
        'display_delivery': [(10.08, 100_000_000_000)],
    }
    source_interior = {100_000_000_000, 100_033_333_333}
    metrics = calculate_display_metrics(streams, source_interior)

    assert metrics['painted_frames'] == 0
    assert metrics['unique_painted_stamps'] == 0
    assert metrics['paint_coverage'] is None  # Unavailable / null rather than 0.0
    assert metrics['observation_to_paint_ms']['n'] == 0
    assert metrics['paint_gap_ms']['n'] == 0


def test_discover_perception_pid_ambiguous_and_non_exact(tmp_path):
    proc_dir = tmp_path / "proc"
    proc_dir.mkdir()

    # PID 101: Bash launcher containing substring (must be rejected)
    p101 = proc_dir / "101"
    p101.mkdir()
    (p101 / "cmdline").write_bytes(b"bash\0-c\0source /path/to/venv && exec python -m uav_perception.yolo_detector\0")

    # PID 102: Grep process with substring in args (must be rejected)
    p102 = proc_dir / "102"
    p102.mkdir()
    (p102 / "cmdline").write_bytes(b"grep\0uav_perception.yolo_detector\0")

    # PID 103: Python process with arbitrary substring arg (not -m or script, must be rejected)
    p103 = proc_dir / "103"
    p103.mkdir()
    (p103 / "cmdline").write_bytes(b"python3\0scripts/other.py\0--search\0uav_perception.yolo_detector\0")

    # With only non-exact / launcher processes, discovery returns None
    pid, ident = discover_perception_pid(proc_dir=proc_dir)
    assert pid is None
    assert ident is None

    # Add PID 201: Unique exact detector module match
    p201 = proc_dir / "201"
    p201.mkdir()
    (p201 / "cmdline").write_bytes(b"/usr/bin/python3\0-m\0uav_perception.yolo_detector\0--ros-args\0")

    pid, ident = discover_perception_pid(proc_dir=proc_dir)
    assert pid == 201
    assert ident == "/usr/bin/python3 -m uav_perception.yolo_detector --ros-args"

    # Add PID 202: Second exact detector module match (ambiguous)
    p202 = proc_dir / "202"
    p202.mkdir()
    (p202 / "cmdline").write_bytes(b"/usr/bin/python3\0-m\0uav_perception.yolo_detector\0--ros-args\0")

    pid, ident = discover_perception_pid(proc_dir=proc_dir)
    assert pid is None
    assert ident == "ambiguous"

    # Explicit PID bypasses scan and retrieves exact identity
    explicit_pid, explicit_ident = discover_perception_pid(explicit_pid=201, proc_dir=proc_dir)
    assert explicit_pid == 201
    assert explicit_ident == "/usr/bin/python3 -m uav_perception.yolo_detector --ros-args"

    # Non-existent explicit PID is marked unavailable
    missing_pid, missing_ident = discover_perception_pid(explicit_pid=999, proc_dir=proc_dir)
    assert missing_pid is None
    assert missing_ident is None
