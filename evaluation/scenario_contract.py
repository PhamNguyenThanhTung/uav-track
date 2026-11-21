"""Simulation-time contract for T2D evaluation, independent of wall clock."""
import math

EPOCH = 40.
ENROLL_END = 42.
READY_DEADLINE = 39.
FRAME_TOLERANCE = .036
STAGES = ((40.,"enrollment"),(50.,"A"),(62.,"B"),(66.,"C"),(82.,"D"),
          (102.,"E"),(162.,"F"),(188.,"G"),(236.,"end"))

# Predeclared Canonical Target State
CANONICAL_WORLD_POSITION = (0.0, -2.0, 3.0)
CANONICAL_WORLD_YAW = 0.0
CANONICAL_WORLD_QUATERNION_WXYZ = (1.0, 0.0, 0.0, 0.0)
CANONICAL_WORLD_VELOCITY = (0.0, 0.0, 0.0)

CANONICAL_NED_POSITION = (0.0, 0.0, -3.0)
CANONICAL_NED_YAW = 1.6733

# Position Hold Contract Thresholds
HOLD_TOLERANCE_XY_M = 0.05
HOLD_TOLERANCE_Z_M = 0.10
HOLD_TOLERANCE_YAW_RAD = 0.03
HOLD_THRESHOLD_LIN_VEL_MPS = 0.05
HOLD_THRESHOLD_ANG_VEL_RPS = 0.05
HOLD_CONSECUTIVE_SAMPLES = 10

# Hard Pose Gates at sim 39 s
UAV_POSE_GATE_DISTANCE_M = 0.02
UAV_POSE_GATE_ANGLE_RAD = 0.01
ACTOR_POSE_GATE_DISTANCE_M = 0.01
ACTOR_POSE_GATE_ANGLE_RAD = 0.01


class Scenario:
    def __init__(self):
        self.transitions=[]
        self.previous=None
        self.ready=False
        self.enrolled=False

    def update(self, sim_time, *, ready=None, enrolled=None):
        if ready is not None:
            self.ready=ready
        if enrolled is not None:
            self.enrolled=enrolled
        if self.previous is not None and sim_time < self.previous:
            raise ValueError("simulation clock reversed")
        self.previous=sim_time
        if sim_time >= READY_DEADLINE and not self.ready:
            raise ValueError("readiness deadline missed")
        if sim_time >= ENROLL_END and not self.enrolled:
            raise ValueError("fixed enrollment window failed")
        for planned,name in STAGES:
            if sim_time >= planned and not any(x["stage"]==name for x in self.transitions):
                delta=sim_time-planned
                self.transitions.append(dict(stage=name,planned=planned,actual=sim_time,delta=delta,
                                             within_tolerance=delta<=FRAME_TOLERANCE+1e-9))
        return self.transitions

    def permits_image(self, stamp):
        return stamp >= EPOCH


def nearest_index(times, target, tolerance=FRAME_TOLERANCE):
    from bisect import bisect_left
    j=bisect_left(times,target)
    candidates=[i for i in (j-1,j) if 0<=i<len(times)]
    if not candidates:
        return None
    i=min(candidates,key=lambda k:abs(times[k]-target))
    return i if abs(times[i]-target)<=tolerance+1e-9 else None


def first_difference(left,right,field,tolerance=FRAME_TOLERANCE):
    times=[r["time"] for r in left]
    for row in right:
        i=nearest_index(times,row["time"],tolerance)
        if i is not None and left[i][field]!=row[field]:
            return dict(left=left[i],right=row,field=field)
    return None


def camera_sequence_ready(samples, minimum=3):
    recent=samples[-minimum:]
    return (len(recent)==minimum and recent[0][1]>0 and recent[0][2]>0
            and all(b[0]>a[0] and a[1:]==b[1:] for a,b in zip(recent,recent[1:])))


def check_hold_sample(ned_x, ned_y, ned_z, heading, lin_vel, ang_vel,
                       canonical_ned=CANONICAL_NED_POSITION, canonical_yaw=CANONICAL_NED_YAW,
                       tolerance_xy=HOLD_TOLERANCE_XY_M, tolerance_z=HOLD_TOLERANCE_Z_M,
                       tolerance_yaw=HOLD_TOLERANCE_YAW_RAD,
                       threshold_lin_vel=HOLD_THRESHOLD_LIN_VEL_MPS,
                       threshold_ang_vel=HOLD_THRESHOLD_ANG_VEL_RPS):
    xy_err = math.hypot(ned_x - canonical_ned[0], ned_y - canonical_ned[1])
    z_err = abs(ned_z - canonical_ned[2])
    yaw_err = abs(math.atan2(math.sin(heading - canonical_yaw), math.cos(heading - canonical_yaw)))
    ok = (xy_err <= tolerance_xy + 1e-9 and z_err <= tolerance_z + 1e-9 and
          yaw_err <= tolerance_yaw + 1e-9 and lin_vel <= threshold_lin_vel + 1e-9 and
          ang_vel <= threshold_ang_vel + 1e-9)
    return ok, dict(xy_err_m=xy_err, z_err_m=z_err, yaw_err_rad=yaw_err,
                    lin_vel_mps=lin_vel, ang_vel_rps=ang_vel)


class PositionHoldGate:
    def __init__(self, required_samples=HOLD_CONSECUTIVE_SAMPLES, deadline=READY_DEADLINE):
        self.required_samples = required_samples
        self.deadline = deadline
        self.consecutive = 0
        self.ready = False
        self.ready_sim_time = None
        self.last_sim_time = None

    def update(self, sim_time, is_valid_sample):
        self.last_sim_time = sim_time
        if self.ready:
            return True
        if sim_time >= self.deadline:
            raise ValueError(f"Readiness deadline {self.deadline:.3f} s reached without stable hold")
        if is_valid_sample:
            self.consecutive += 1
            if self.consecutive >= self.required_samples:
                self.ready = True
                self.ready_sim_time = sim_time
                return True
        else:
            self.consecutive = 0
        return False


def euclidean_distance_3d(p1, p2):
    return math.sqrt(sum((a - b)**2 for a, b in zip(p1, p2)))


def quaternion_angular_distance(q1, q2):
    dot = abs(sum(a * b for a, b in zip(q1, q2)))
    return 2.0 * math.acos(min(1.0, dot))


def check_uav_pose_gate(pose1, pose2, max_dist=UAV_POSE_GATE_DISTANCE_M, max_angle=UAV_POSE_GATE_ANGLE_RAD):
    dist = euclidean_distance_3d(pose1["position"], pose2["position"])
    ang = quaternion_angular_distance(pose1["quaternion_wxyz"], pose2["quaternion_wxyz"])
    return (dist <= max_dist + 1e-9 and ang <= max_angle + 1e-9), dist, ang
