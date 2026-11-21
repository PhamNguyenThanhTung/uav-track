#!/usr/bin/env python3
"""Passive Gazebo/ROS performance capture; optional measured Qt image display."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import threading
import time

import numpy as np
try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from rosgraph_msgs.msg import Clock
    import gz.transport13
    from gz.msgs10.image_pb2 import Image as GzImage
    from gz.msgs10.clock_pb2 import Clock as GzClock
except ImportError:
    rclpy = None


def percentiles(values):
    values = [float(v) for v in values if v is not None and np.isfinite(v)]
    return dict(n=len(values), p50=float(np.median(values)),
                p95=float(np.percentile(values, 95)), max=float(max(values))) if values else dict(n=0)


def cdr_stamp(data):
    if len(data) < 12 or data[1] not in (0, 1):
        raise ValueError('Expected standard CDR sensor_msgs/Image encapsulation')
    sec, nanosec = struct.unpack_from('<iI' if data[1] == 1 else '>iI', data, 4)
    return sec * 1_000_000_000 + nanosec


def frame_metrics(row):
    """Wall durations and source-clock ages are separate; missing RMW stays null."""
    def wall(end, start):
        return (row[end] - row[start]) / 1e6 if row.get(end) and row.get(start) else None
    result = {k: row.get(k) for k in ('image_decode_ms', 'yolo_ms', 'tracker_ms', 'reid_ms',
              'gmc_ms', 'reid_crop_ms', 'reid_preprocess_ms', 'reid_backend_ms', 'guard_ms', 'processing_ms',
              'guard_diagnostics_ms', 'annotation_publish_ms', 'processing_thread_cpu_ms',
              'image_callback_ms', 'clock_last_queue_ms', 'reid_input_copy_ms', 'reid_ort_ms', 'reid_output_copy_ms')}
    result.update(dds_transport_ms=wall('rmw_received_wall_ns', 'rmw_published_wall_ns'),
                  queue_wait_wall_ms=wall('callback_wall_ns', 'rmw_received_wall_ns'),
                  callback_to_processing_ms=wall('processing_start_mono_ns', 'callback_mono_ns'),
                  decision_publish_ms=wall('output_publish_mono_ns', 'guard_decision_mono_ns'),
                  control_path_ms=wall('output_publish_mono_ns', 'processing_start_mono_ns'),
                  display_diagnostics_ms=wall('complete_mono_ns', 'output_publish_mono_ns'))
    for name, key in [('receive_age_source_ms', 'receive_source_clock_ns'),
                      ('decision_age_source_ms', 'guard_decision_source_clock_ns'),
                      ('output_age_source_ms', 'output_source_clock_ns')]:
        result[name] = (row[key] - row['source_stamp_ns']) / 1e6 if key in row else None
    for k, v in row.get('yolo_stages_ms', {}).items():
        result['yolo_' + k + '_ms'] = v
    if row.get('tracker_ms') is not None:
        result['association_adapter_ms'] = row['tracker_ms'] - row.get('reid_ms', 0) - row.get('gmc_ms', 0)
    return result


def calculate_display_metrics(streams, source_interior, max_clock_staleness=1.0):
    """Join native observation, annotated arrival and Qt paint by exact source stamp."""
    import bisect
    paints = streams.get('paint', [])
    if not paints:
        return {
            'paint_gap_ms': percentiles([]),
            'observation_to_paint_ms': percentiles([]),
            'ros_observation_to_paint_ms': percentiles([]),
            'delivery_to_paint_ms': percentiles([]),
            'paint_source_clock_age_ms': percentiles([]),
            'paint_coverage': None,
            'painted_frames': 0,
            'unique_painted_stamps': 0,
            'real_time_factor': None,
        }

    paint_gaps = []
    for i in range(1, len(paints)):
        gap = (paints[i][0] - paints[i - 1][0]) * 1000.0
        if gap >= 0:
            paint_gaps.append(gap)

    source_by_stamp = {}
    for mono, stamp in streams.get('source', []):
        source_by_stamp.setdefault(stamp, []).append(mono)

    ros_by_stamp = {}
    for mono, stamp in streams.get('ros_camera_observer', []):
        ros_by_stamp.setdefault(stamp, []).append(mono)

    delivery_by_stamp = {}
    for mono, stamp in streams.get('display_delivery', []):
        delivery_by_stamp.setdefault(stamp, []).append(mono)

    obs_to_paint = []
    ros_to_paint = []
    delivery_to_paint = []
    sim_clock_paint_ages = []

    clock_events = streams.get('gz_clock') or streams.get('clock', [])
    clock_monos = [c[0] for c in clock_events]
    clock_sims = [c[1] for c in clock_events]

    for paint_mono, stamp in paints:
        src_cands = [m for m in source_by_stamp.get(stamp, []) if m <= paint_mono]
        if src_cands:
            delta = (paint_mono - src_cands[0]) * 1000.0
            if delta >= 0:
                obs_to_paint.append(delta)

        ros_cands = [m for m in ros_by_stamp.get(stamp, []) if m <= paint_mono]
        if ros_cands:
            delta = (paint_mono - ros_cands[0]) * 1000.0
            if delta >= 0:
                ros_to_paint.append(delta)

        del_cands = [m for m in delivery_by_stamp.get(stamp, []) if m <= paint_mono]
        if del_cands:
            delta = (paint_mono - del_cands[0]) * 1000.0
            if delta >= 0:
                delivery_to_paint.append(delta)

        if clock_monos:
            idx = bisect.bisect_right(clock_monos, paint_mono) - 1
            if idx >= 0:
                clock_delay = paint_mono - clock_monos[idx]
                clock_age = (clock_sims[idx] - stamp) / 1e6
                if 0 <= clock_delay <= max_clock_staleness and clock_age >= 0:
                    sim_clock_paint_ages.append(clock_age)

    painted_stamps = {stamp for _, stamp in paints}
    coverage = (len(painted_stamps & source_interior) / len(source_interior)) if source_interior else None

    rtf = None
    if len(clock_events) > 1:
        wall_dur = clock_events[-1][0] - clock_events[0][0]
        if wall_dur > 0:
            rtf = float(((clock_events[-1][1] - clock_events[0][1]) / 1e9) / wall_dur)

    return {
        'paint_gap_ms': percentiles(paint_gaps),
        'observation_to_paint_ms': percentiles(obs_to_paint),
        'ros_observation_to_paint_ms': percentiles(ros_to_paint),
        'delivery_to_paint_ms': percentiles(delivery_to_paint),
        'paint_source_clock_age_ms': percentiles(sim_clock_paint_ages),
        'paint_coverage': coverage,
        'painted_frames': len(paints),
        'unique_painted_stamps': len(painted_stamps),
        'real_time_factor': rtf,
    }


def discover_perception_pid(explicit_pid=None, proc_dir=Path('/proc'), target_module='uav_perception.yolo_detector'):
    """Discover perception detector PID and identity.

    Requires an explicit PID or a unique exact argv/module match.
    If ambiguous or not found, returns (None, None) or (None, 'ambiguous').
    """
    proc_path = Path(proc_dir)
    target_bytes = target_module.encode('utf-8') if isinstance(target_module, str) else target_module

    if explicit_pid is not None:
        try:
            pid = int(explicit_pid)
            entry = proc_path / str(pid)
            if not entry.is_dir():
                return None, None
            cmdline = (entry / 'cmdline').read_bytes()
            argv = [a for a in cmdline.split(b'\0') if a]
            identity = ' '.join(a.decode('utf-8', errors='replace') for a in argv) if argv else str(pid)
            return pid, identity
        except (ValueError, FileNotFoundError, ProcessLookupError, PermissionError):
            return None, None

    if not proc_path.is_dir():
        return None, None

    matches = []
    for proc_entry in proc_path.iterdir():
        if proc_entry.name.isdigit():
            try:
                cmdline = (proc_entry / 'cmdline').read_bytes()
                argv = [a for a in cmdline.split(b'\0') if a]
                if not argv:
                    continue
                exe_name = Path(argv[0].decode('utf-8', errors='replace')).name
                is_python = ('python' in exe_name) or exe_name.endswith('yolo_detector')
                if not is_python:
                    continue

                is_exact = False
                for i in range(len(argv) - 1):
                    if argv[i] == b'-m' and argv[i + 1] == target_bytes:
                        is_exact = True
                        break
                if not is_exact and len(argv) >= 2:
                    script_arg = argv[1]
                    if script_arg.endswith(b'/yolo_detector.py') or script_arg == b'yolo_detector.py':
                        is_exact = True
                if not is_exact and (argv[0].endswith(b'yolo_detector') or argv[0] == target_bytes):
                    is_exact = True

                if is_exact:
                    pid = int(proc_entry.name)
                    identity = ' '.join(a.decode('utf-8', errors='replace') for a in argv)
                    matches.append((pid, identity))
            except (FileNotFoundError, ProcessLookupError, PermissionError):
                pass

    if len(matches) == 1:
        return matches[0]
    elif len(matches) > 1:
        return None, 'ambiguous'
    return None, None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=60.)
    parser.add_argument('--warmup-frames', type=int, default=10)
    parser.add_argument('--stop-source-time', type=float)
    parser.add_argument('--perception-pid', type=int)
    parser.add_argument('--gz-clock-topic')
    parser.add_argument('--display', action='store_true')
    parser.add_argument('--no-annotated-observer', action='store_true')
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    events = {k: [] for k in ('source', 'clock', 'gz_clock', 'diagnostics', 'ros_camera_observer', 'display_delivery', 'paint', 'performance', 'resource')}
    latest = [None]
    stop = threading.Event()
    def finish(*_args): stop.set()
    signal.signal(signal.SIGINT, finish); signal.signal(signal.SIGTERM, finish)
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    if rclpy is None:
        raise RuntimeError("rclpy and gz are required to run the profiler node")
    node = Node('perception_pipeline_profiler')
    executor = SingleThreadedExecutor(); executor.add_node(node)
    started = time.monotonic(); window = [None]
    source_node = gz.transport13.Node()
    def source(msg):
        events['source'].append((time.monotonic(), int(msg.header.stamp.sec)*1_000_000_000+int(msg.header.stamp.nsec)))
    assert source_node.subscribe(GzImage, '/custom_x500/camera/image_raw', source)
    if args.gz_clock_topic:
        assert source_node.subscribe(GzClock, args.gz_clock_topic, lambda m: events['gz_clock'].append(
            (time.monotonic(), m.sim.sec * 1_000_000_000 + m.sim.nsec)))
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Clock, '/clock', lambda m: events['clock'].append(
        (time.monotonic(), m.clock.sec * 1_000_000_000 + m.clock.nanosec)), qos)
    node.create_subscription(Image, '/custom_x500/camera/image_raw',
                             lambda data: events['ros_camera_observer'].append((time.monotonic(), cdr_stamp(data))), qos, raw=True)
    log = (args.output_dir/'performance.jsonl').open('w', buffering=1)
    completed = [0]
    def performance(message):
        row = json.loads(message.data); now = time.monotonic()
        if row['status'] in ('processed', 'expired_output'):
            completed[0] += 1
        if window[0] is None and completed[0] > args.warmup_frames:
            window[0] = now
        events['performance'].append((now, row)); log.write(json.dumps(dict(observed_mono=now, **row))+'\n')
        if args.stop_source_time is not None and row['source_stamp_ns'] >= args.stop_source_time*1e9:
            stop.set()
    node.create_subscription(String, '/yolo/performance', performance, 100)
    node.create_subscription(String, '/yolo/diagnostics_performance', lambda m: events['diagnostics'].append(
        (time.monotonic(), json.loads(m.data))), 100)
    if args.display:
        from PyQt5.QtWidgets import QApplication, QWidget
        from PyQt5.QtGui import QImage, QPainter, QColor
        from PyQt5.QtCore import QTimer, Qt
        app = QApplication([])
        def image(msg):
            stamp = int(msg.header.stamp.sec)*1_000_000_000+int(msg.header.stamp.nanosec)
            events['display_delivery'].append((time.monotonic(), stamp))
            fmt = {'rgb8': QImage.Format_RGB888, 'bgr8': QImage.Format_BGR888,
                   'mono8': QImage.Format_Grayscale8, '8uc1': QImage.Format_Grayscale8}[msg.encoding.lower()]
            latest[0] = (stamp, QImage(bytes(msg.data), msg.width, msg.height, msg.step, fmt).copy())
        node.create_subscription(Image, '/yolo/annotated_image', image, qos)
        class Viewer(QWidget):
            painted_stamp = None
            def paintEvent(self, event):
                painter = QPainter(self); painter.fillRect(self.rect(), QColor('#18212f'))
                current = latest[0]
                if current is not None:
                    painter.drawImage(self.rect().adjusted(0, 0, 0, -40), current[1])
                    if current[0] != self.painted_stamp:
                        events['paint'].append((time.monotonic(), current[0])); self.painted_stamp = current[0]
                now = time.monotonic(); fps = sum(t > now-5 for t, _ in events['paint'])/5
                painter.setPen(Qt.white); painter.drawText(15, self.height()-15, f'Actual unique frames painted: {fps:.1f} FPS (5 s)')
        viewer = Viewer(); viewer.setWindowTitle('PERCEPTION AUDIT — actual painted frames'); viewer.resize(960, 580); viewer.show()
        def refresh():
            viewer.update()
            if stop.is_set(): app.quit()
        timer = QTimer(); timer.timeout.connect(refresh); timer.start(16)
    elif not args.no_annotated_observer:
        node.create_subscription(Image, '/yolo/annotated_image',
                                 lambda data: events['display_delivery'].append((time.monotonic(), cdr_stamp(data))), qos, raw=True)
    discovered_pid = [args.perception_pid]
    discovered_identity = [None]
    if args.perception_pid is not None:
        p, ident = discover_perception_pid(explicit_pid=args.perception_pid)
        discovered_pid[0] = p
        discovered_identity[0] = ident

    def resource():
        previous = None
        while not stop.wait(1.):
            row = dict(mono=time.monotonic(), wall=time.time())
            pid = discovered_pid[0]
            if not pid and args.perception_pid is None:
                p, ident = discover_perception_pid(target_module='uav_perception.yolo_detector')
                if p:
                    discovered_pid[0] = p
                    discovered_identity[0] = ident
                elif ident == 'ambiguous':
                    discovered_identity[0] = 'ambiguous'
            pid = discovered_pid[0]
            if pid:
                row['perception_pid'] = pid
                if discovered_identity[0]:
                    row['perception_process'] = discovered_identity[0]
                try:
                    path = Path('/proc')/str(pid); raw = (path/'stat').read_text(); fields=raw[raw.rfind(')')+2:].split()
                    ticks = int(fields[11])+int(fields[12]); rss = int(fields[21])*os.sysconf('SC_PAGE_SIZE')
                    if previous: row['perception_cpu_pct']=100*(ticks-previous[1])/(os.sysconf('SC_CLK_TCK')*(row['mono']-previous[0]))
                    previous=(row['mono'],ticks); row['perception_rss_bytes']=rss
                    row['thread_cpu_ticks'] = {}
                    for task in (path/'task').iterdir():
                        try:
                            raw_task=(task/'stat').read_text(); f=raw_task[raw_task.rfind(')')+2:].split()
                            row['thread_cpu_ticks'][task.name] = int(f[11])+int(f[12])
                        except (FileNotFoundError, ProcessLookupError): pass
                except (FileNotFoundError, ProcessLookupError): pass
            try:
                gpu = subprocess.run(['nvidia-smi','--query-gpu=utilization.gpu,memory.used,power.draw','--format=csv,noheader,nounits'],capture_output=True,text=True,timeout=3)
                if gpu.returncode==0:
                    values=gpu.stdout.strip().splitlines()[0].split(',');row.update(gpu_util_pct=float(values[0]),gpu_memory_mib=float(values[1]),gpu_power_w=float(values[2]))
            except (FileNotFoundError,subprocess.TimeoutExpired,ValueError): pass
            events['resource'].append(row)
            if window[0] is not None and row['mono']-window[0]>=args.duration: stop.set()
            if row['mono']-started>args.duration+120: stop.set()
    worker=threading.Thread(target=executor.spin,daemon=True); worker.start()
    sampler=threading.Thread(target=resource,daemon=True); sampler.start()
    try:
        if args.display: app.exec_()
        else:
            deadline=started+args.duration+120
            while not stop.wait(.1):
                if time.monotonic()>deadline: stop.set()
    finally:
        stop.set();executor.shutdown();worker.join(5);node.destroy_node();rclpy.try_shutdown();log.close()
    end=time.monotonic(); begin=window[0] if window[0] is not None else end; elapsed=max(end-begin,.001)
    streams={k:[r for r in v if begin<=r[0]<=end] for k,v in events.items() if k!='resource'}
    rows=[r for _,r in streams['performance'] if r['status'] in ('processed','expired_output')]
    metrics=[frame_metrics(r) for r in rows];keys=set().union(*(r.keys() for r in metrics)) if metrics else set()
    resources=[r for r in events['resource'] if begin<=r['mono']<=end]
    stamps=[r['source_stamp_ns'] for _,r in streams['performance']]
    bounds=(min(stamps),max(stamps)) if stamps else (1,0)
    source_interior={s for _,s in events['source'] if bounds[0]<=s<=bounds[1]}
    offsets=[r['callback_wall_ns']/1e9-r['callback_mono_ns']/1e9 for r in rows if 'callback_wall_ns' in r]
    summary=dict(window_wall_s=elapsed,warmup_completed_frames=args.warmup_frames,completed_frames=len(rows),
        fps={k:len(v)/elapsed for k,v in streams.items() if k!='performance'},processing_fps=len(rows)/elapsed,
        receive_callback_fps=((max(r['received'] for _, r in streams['performance']) -
                               min(r['received'] for _, r in streams['performance']) + 1)/elapsed
                              if streams['performance'] else 0.),
        stages_ms={k:percentiles([r.get(k) for r in metrics]) for k in sorted(keys)},
        resources={k:percentiles([r.get(k) for r in resources]) for k in ('perception_cpu_pct','perception_rss_bytes','gpu_util_pct','gpu_memory_mib','gpu_power_w')},
        perception_pid=discovered_pid[0],
        perception_process=discovered_identity[0],
        statuses=dict(Counter(r['status'] for _,r in streams['performance'])),
        skipped_source_stamps_interior=len(source_interior-set(stamps)),source_stamps_interior=len(source_interior),
        clock_wall_minus_monotonic_range_ms=(max(offsets)-min(offsets))*1000 if offsets else None,
        source_window_ns=[min(stamps),max(stamps)] if stamps else None,
        graph_active_frames=sum(bool(r.get('cuda_graph_active')) for r in rows),
        reid_crops=dict(Counter(r.get('reid_crops',0) for r in rows)))
    summary['diagnostics_worker_ms'] = {key: percentiles([r.get(key) for _, r in streams['diagnostics']])
        for key in ('diagnostics_queue_ms', 'guard_diagnostics_ms', 'annotation_publish_ms')}
    summary['diagnostics_replaced'] = max([r.get('diagnostics_replaced', 0) for r in rows], default=0)
    summary.update(calculate_display_metrics(streams, source_interior))
    if len(rows)>1 and 'clock_callbacks' in rows[0]:
        clock_wall=(rows[-1]['complete_mono_ns']-rows[0]['complete_mono_ns'])/1e9
        summary['perception_clock_callback_fps']=(rows[-1]['clock_callbacks']-rows[0]['clock_callbacks'])/clock_wall
        summary['clock_callback_cpu_pct']=100*(rows[-1]['clock_callback_cpu_ns']-rows[0]['clock_callback_cpu_ns'])/1e9/clock_wall
        summary['clock_callback_threads']=rows[-1].get('clock_executor_threads')
    (args.output_dir/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    (args.output_dir/'streams.json').write_text(json.dumps({k:v for k,v in streams.items() if k!='performance'})+'\n')
    (args.output_dir/'resources.json').write_text(json.dumps(events['resource'])+'\n')
    print(json.dumps(summary,indent=2))


if __name__ == '__main__':main()
