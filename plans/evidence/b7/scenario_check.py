#!/usr/bin/env python3
"""B7 follow-world trajectories: single source for the SDF and the clearance check.

All coordinates are Gazebo ENU metres. The UAV spawns at ENU (0, -2) and the
hold reference is NED (0, 0), i.e. ENU (0, -2). Actor z is 1.0 (existing worlds'
convention for these meshes).

    python3 plans/evidence/b7/scenario_check.py --write-world simulation/worlds/b7_follow_test.sdf
    python3 plans/evidence/b7/scenario_check.py            # print clearance report

The predicted UAV path uses the D4 law from design.md section 4.3 in a simplified
kinematic form (no perception noise, perfect estimate, slew 0.5 m/s, geofence 8 m,
min target distance 2.5 m, deadband 0.5 m). It is a planning aid, not evidence.
"""
import argparse
import math
import sys
from pathlib import Path

REF = (0.0, -2.0)  # hold reference in ENU
STOP_TIME_S = 262.0
STANDOFF = 4.0
GEOFENCE = 8.0
MIN_DIST = 2.5
DEADBAND = 0.5
SLEW = 0.5
Z = 1.0

# (t, x, y) waypoints. A is <= 0.4 m/s everywhere except the one fast segment.
TRAJ = {
    "person_a": [
        (0, 0.0, 0.2), (40, 0.0, 0.2),
        (75, 0.0, 10.0), (95, 0.0, 10.0),      # walk away to ~12 m from the reference, stop
        (120, 6.0, 10.0), (135, 6.0, 10.0),    # lateral turn
        (165, 0.0, 2.0), (185, 0.0, 2.0),      # come back, not inside min distance
        (192, 14.0, 2.0), (202, 14.0, 2.0),    # fast out-of-FOV segment (2 m/s)
        (242, 0.0, 2.0), (262, 0.0, 2.0),      # slow return
    ],
    "person_b": [  # noqa
        (0, -6.0, 9.0), (70, -6.0, 9.0),
        (100, 6.0, 9.0),                       # crossing 1: passes A standing at (0, 10)
        (135, -3.0, 11.0),                     # crossing 2: passes A walking east
        (262, -3.0, 11.0),
    ],
    "person_c": [
        (0, 7.0, 3.0), (140, 7.0, 3.0),
        (176, -1.0, 9.0),                      # crosses A's return path behind A
        (262, -1.0, 9.0),
    ],
}


def pos(name, t):
    wp = TRAJ[name]
    if t <= wp[0][0]:
        return wp[0][1:]
    for (t0, x0, y0), (t1, x1, y1) in zip(wp, wp[1:]):
        if t <= t1:
            f = (t - t0) / (t1 - t0)
            return x0 + f * (x1 - x0), y0 + f * (y1 - y0)
    return wp[-1][1:]


def predict_uav(dt=0.1):
    """Predicted UAV ENU path following A with the simplified D4 law."""
    ux, uy = 0.0, -2.0
    path = []
    n = int(STOP_TIME_S / dt)
    for i in range(n + 1):
        t = i * dt
        ax, ay = pos("person_a", t)
        # Follow only while A is inside a rough visibility range of the UAV.
        d = math.hypot(ax - ux, ay - uy)
        if t >= 30.0 and d < 9.0:
            bx, by = ux - ax, uy - ay
            nb = math.hypot(bx, by) or 1.0
            dx, dy = ax + STANDOFF * bx / nb, ay + STANDOFF * by / nb
            # Geofence about the reference.
            gx, gy = dx - REF[0], dy - REF[1]
            gn = math.hypot(gx, gy)
            if gn > GEOFENCE:
                dx, dy = REF[0] + gx * GEOFENCE / gn, REF[1] + gy * GEOFENCE / gn
            if math.hypot(dx - ax, dy - ay) >= MIN_DIST and math.hypot(dx - ux, dy - uy) > DEADBAND:
                step = SLEW * dt
                e = math.hypot(dx - ux, dy - uy)
                k = min(1.0, step / e)
                ux, uy = ux + k * (dx - ux), uy + k * (dy - uy)
        path.append((t, ux, uy))
    return path


def report(min_clear=3.0):
    path = predict_uav()
    worst = {}
    for name in ("person_b", "person_c"):
        best = (1e9, 0.0)
        for t, ux, uy in path:
            px, py = pos(name, t)
            d = math.hypot(px - ux, py - uy)
            if d < best[0]:
                best = (d, t)
        worst[name] = best
    a_dist = [(math.hypot(pos("person_a", t)[0] - ux, pos("person_a", t)[1] - uy), t) for t, ux, uy in path]
    a_min = min(a_dist)
    # Crossing check: closest approach of B / C to A.
    cross = {}
    for name in ("person_b", "person_c"):
        cross[name] = min((math.hypot(pos(name, t)[0] - pos("person_a", t)[0],
                                      pos(name, t)[1] - pos("person_a", t)[1]), t)
                          for t in [i * 0.1 for i in range(int(STOP_TIME_S / 0.1))])
    max_speed_a = max(
        math.hypot(x1 - x0, y1 - y0) / (t1 - t0)
        for (t0, x0, y0), (t1, x1, y1) in zip(TRAJ["person_a"], TRAJ["person_a"][1:]) if t1 > t0)
    # Speed of A outside the fast segment.
    slow_max = max(
        math.hypot(x1 - x0, y1 - y0) / (t1 - t0)
        for (t0, x0, y0), (t1, x1, y1) in zip(TRAJ["person_a"], TRAJ["person_a"][1:])
        if t1 > t0 and not (t0 == 185 and t1 == 192))
    a_ref_max = max(math.hypot(pos("person_a", t)[0] - REF[0], pos("person_a", t)[1] - REF[1])
                    for t in range(0, int(STOP_TIME_S)))
    uav_ref_max = max(math.hypot(ux - REF[0], uy - REF[1]) for _, ux, uy in path)
    out = {
        "uav_clearance_to_B_C_min_m": {k: round(v[0], 2) for k, v in worst.items()},
        "uav_clearance_time_s": {k: round(v[1], 1) for k, v in worst.items()},
        "uav_min_distance_to_A_m": round(a_min[0], 2),
        "closest_approach_to_A_m": {k: (round(v[0], 2), round(v[1], 1)) for k, v in cross.items()},
        "A_speed_outside_fast_segment_max_mps": round(slow_max, 3),
        "A_fast_segment_speed_mps": round(max_speed_a, 3),
        "A_max_distance_from_reference_m": round(a_ref_max, 2),
        "uav_max_distance_from_reference_m": round(uav_ref_max, 2),
        "uav_final_enu": [round(path[-1][1], 2), round(path[-1][2], 2)],
        "clearance_ok": all(v[0] >= min_clear for v in worst.values()),
    }
    return out, path


ACTOR_TEMPLATE = """    <actor name="{name}">
      <skin>
        <filename>model://tracking_3_people_test/meshes/{name}.dae</filename>
        <scale>1.0</scale>
      </skin>
      <animation name="walking">
        <filename>model://tracking_3_people_test/meshes/{name}.dae</filename>
        <scale>1.0</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <script>
        <loop>true</loop>
        <delay_start>0.0</delay_start>
        <auto_start>true</auto_start>
        <trajectory id="0" type="walking" tension="0.25">
{waypoints}
        </trajectory>
      </script>
    </actor>
"""


def actor_xml(name):
    wp = TRAJ[name]
    lines = []
    for i, (t, x, y) in enumerate(wp):
        # Face the direction of the next move; keep the last heading when stationary.
        j = i
        yaw = 0.0
        while j + 1 < len(wp):
            dx, dy = wp[j + 1][1] - x, wp[j + 1][2] - y
            if math.hypot(dx, dy) > 1e-6:
                yaw = math.atan2(dy, dx)
                break
            j += 1
        lines.append(
            f"          <waypoint>\n            <time>{t:.1f}</time>\n"
            f"            <pose>{x:.3f} {y:.3f} {Z:.3f} 0 0 {yaw:.4f}</pose>\n          </waypoint>")
    return ACTOR_TEMPLATE.format(name=name, waypoints="\n".join(lines))


def write_world(path, template):
    text = Path(template).read_text(encoding="utf-8")
    head = text[:text.index('    <actor name="person_a">')]
    tail = text[text.index("    <include>"):]
    head = head.replace('world name="target_reacquisition_test"', 'world name="b7_follow_test"')
    body = "".join(actor_xml(n) for n in ("person_a", "person_b", "person_c"))
    Path(path).write_text(head + body + tail, encoding="utf-8")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--write-world")
    ap.add_argument("--template", default="simulation/worlds/target_reacquisition_test.sdf")
    ap.add_argument("--csv")
    args = ap.parse_args()
    out, path = report()
    for k, v in out.items():
        print(f"{k}: {v}")
    if args.csv:
        with open(args.csv, "w", encoding="utf-8") as f:
            f.write("t,uav_x,uav_y,a_x,a_y,b_x,b_y,c_x,c_y\n")
            for t, ux, uy in path[::10]:
                f.write(",".join(f"{v:.3f}" for v in (
                    t, ux, uy, *pos("person_a", t), *pos("person_b", t), *pos("person_c", t))) + "\n")
    if args.write_world:
        write_world(args.write_world, args.template)
        print(f"wrote {args.write_world}")
    return 0 if out["clearance_ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
