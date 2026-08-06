import math
import numpy as np
from scipy.spatial.transform import Rotation as R

from .debug_utils import get_package_logger, get_throttled

_logger = None
_throttled = None

def _ensure_logger():
    global _logger, _throttled
    if _logger is None:
        _logger = get_package_logger('kinematics')
        _throttled = get_throttled(_logger)


COXA_LENGTH = 45.05032
FEMUR_LENGTH = 77.03
TIBIA_LENGTH = 123.0

LEG_MOUNT_X = (93.205, 0.0, -93.205, -93.205, 0.0, 93.205)
LEG_MOUNT_Y = (50.98, 73.53, 50.98, -50.98, -73.535, -50.98)
LEG_MOUNT_ANGLE = (math.pi/4, math.pi/2, 3*math.pi/4,
                   -3*math.pi/4, -math.pi/2, -math.pi/4)


def set_leg_position(leg_id, position):
    leg_idx = leg_id - 1
    fx, fy, fz = position
    mx = LEG_MOUNT_X[leg_idx]
    my = LEG_MOUNT_Y[leg_idx]
    mount_angle = LEG_MOUNT_ANGLE[leg_idx]

    lx = fx - mx
    ly = fy - my
    lz = fz

    coxa_angle = math.atan2(ly, lx) - mount_angle

    cos_c = math.cos(coxa_angle + mount_angle)
    sin_c = math.sin(coxa_angle + mount_angle)
    proj_x = lx * cos_c + ly * sin_c
    proj_y = -lx * sin_c + ly * cos_c

    xy_dist = proj_x - COXA_LENGTH
    if xy_dist < 0:
        _ensure_logger()
        _throttled.warn(f'ik_singularity_leg{leg_id}', 'IK singularity: leg {} xy_dist={:.3f} < 0 — clamped to 0.01', leg_id, xy_dist)
        xy_dist = 0.01
    z_dist = -lz

    d = math.sqrt(xy_dist * xy_dist + z_dist * z_dist)

    if d >= FEMUR_LENGTH + TIBIA_LENGTH:
        _ensure_logger()
        _throttled.warn(f'ik_unreachable_far_leg{leg_id}', 'IK unreachable: leg {} target too far (d={:.1f}mm >= {:.1f}mm limit)',
                        leg_id, d, FEMUR_LENGTH + TIBIA_LENGTH)
        femur_angle = -math.atan2(z_dist, xy_dist)
        tibia_angle = 0.0
    elif d <= abs(FEMUR_LENGTH - TIBIA_LENGTH):
        _ensure_logger()
        _throttled.warn(f'ik_unreachable_close_leg{leg_id}', 'IK unreachable: leg {} target too close (d={:.1f}mm <= {:.1f}mm limit)',
                        leg_id, d, abs(FEMUR_LENGTH - TIBIA_LENGTH))
        femur_angle = -math.atan2(z_dist, xy_dist)
        tibia_angle = math.pi
    else:
        f2 = FEMUR_LENGTH * FEMUR_LENGTH
        t2 = TIBIA_LENGTH * TIBIA_LENGTH
        d2 = d * d
        cos_tibia = (f2 + t2 - d2) / (2.0 * FEMUR_LENGTH * TIBIA_LENGTH)
        cos_tibia = max(-1.0, min(1.0, cos_tibia))
        tibia_angle = math.pi - math.acos(cos_tibia)
        cos_femur = (f2 + d2 - t2) / (2.0 * FEMUR_LENGTH * d)
        cos_femur = max(-1.0, min(1.0, cos_femur))
        alpha = math.acos(cos_femur)
        beta = math.atan2(z_dist, xy_dist)
        femur_angle = -(alpha + beta)

    return (coxa_angle, femur_angle, tibia_angle)


def transform_pose(leg, position, translate, quat):
    qx, qy, qz, qw = quat
    tx, ty, tz = translate
    px, py, pz = position

    r = R.from_quat([qx, qy, qz, qw])
    inv_r = r.inv()
    rpy = inv_r.as_euler('xyz', degrees=False)

    yaw = rpy[2]
    pitch = rpy[1]
    roll = rpy[0]

    c_y = math.cos(-yaw)
    s_y = math.sin(-yaw)
    c_p = math.cos(pitch)
    s_p = math.sin(pitch)
    c_r = math.cos(roll)
    s_r = math.sin(roll)

    leg_idx = leg - 1 if isinstance(leg, int) else int(leg) - 1
    mx = LEG_MOUNT_X[leg_idx]
    my = LEG_MOUNT_Y[leg_idx]

    rx = px - mx
    ry = py - my
    rz = pz

    x1 = c_y * rx - s_y * ry
    y1 = s_y * rx + c_y * ry
    z1 = rz
    x2 = c_p * x1 + s_p * z1
    y2 = y1
    z2 = -s_p * x1 + c_p * z1
    x3 = x2
    y3 = c_r * y2 - s_r * z2
    z3 = s_r * y2 + c_r * z2

    nx = x3 - tx + mx
    ny = y3 - ty + my
    nz = z3 - tz

    return (nx, ny, nz)


def set_step_mode(sub_action_num, i, start_pose, gait, stride, height, direction, rotation):
    num_legs = 6
    if gait == 1:
        active_legs = [i % num_legs]
        direction_offset = [math.radians(0), math.radians(60), math.radians(120),
                            math.radians(180), math.radians(240), math.radians(300)]
    elif gait == 2:
        active_legs = [(i * 2) % num_legs, (i * 2 + 2) % num_legs, (i * 2 + 4) % num_legs]
        direction_offset = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    else:
        _ensure_logger()
        _throttled.warn('gait_unknown_setstep', 'set_step_mode: unknown gait {} — falling back to single-leg pattern', gait)
        active_legs = [(i * 2 + 1) % num_legs]
        direction_offset = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    if not isinstance(start_pose, (list, tuple)):
        start_pose = list(start_pose)
    start_pose = [list(p) for p in start_pose]
    poses = []

    cos_d = math.cos(direction)
    sin_d = math.sin(direction)

    for j in range(sub_action_num):
        t = j / max(sub_action_num - 1, 1)
        step = [list(p) for p in start_pose]

        for leg in active_legs:
            lx = LEG_MOUNT_X[leg]
            ly = LEG_MOUNT_Y[leg]
            off_x = cos_d * stride * t
            off_y = sin_d * stride * t
            swing_z = height * math.sin(math.pi * t)
            step[leg][0] = start_pose[leg][0] + off_x
            step[leg][1] = start_pose[leg][1] + off_y
            step[leg][2] = start_pose[leg][2] - swing_z

        for leg in range(num_legs):
            if leg not in active_legs and rotation != 0:
                mx = LEG_MOUNT_X[leg]
                my = LEG_MOUNT_Y[leg]
                rx = step[leg][0] - mx
                ry = step[leg][1] - my
                rot_per_step = rotation / sub_action_num
                cos_r = math.cos(-rot_per_step)
                sin_r = math.sin(-rot_per_step)
                n_rx = cos_r * rx - sin_r * ry
                n_ry = sin_r * rx + cos_r * ry
                step[leg][0] = n_rx + mx
                step[leg][1] = n_ry + my

        poses.append([tuple(p) for p in step])

    flat = []
    for pose in poses:
        for p in pose:
            flat.extend(p)
    return flat


def cmd_vel_basic_data(velocity_x, velocity_y, angular_z, period):
    vx = velocity_x
    vy = velocity_y
    az = angular_z

    aep_offset_x = vx * period * 0.5
    aep_offset_y = vy * period * 0.5
    theta = az * period * 0.5
    frac_theta_2_sin = math.sin(theta)
    frac_theta_2_cos = math.cos(theta)

    return (aep_offset_x, aep_offset_y, frac_theta_2_sin, frac_theta_2_cos)


def cmd_vel_aep_pep(cur_pose, aep_offset_x, aep_offset_y, frac_theta_2_sin, frac_theta_2_cos):
    aep = []
    pep = []
    for i, p in enumerate(cur_pose):
        mx = LEG_MOUNT_X[i]
        my = LEG_MOUNT_Y[i]
        rx = p[0] - mx
        ry = p[1] - my

        rx_aep = frac_theta_2_cos * rx - frac_theta_2_sin * ry + aep_offset_x
        ry_aep = frac_theta_2_sin * rx + frac_theta_2_cos * ry + aep_offset_y
        aep.append((rx_aep + mx, ry_aep + my, p[2]))

        rx_pep = frac_theta_2_cos * rx - frac_theta_2_sin * ry - aep_offset_x
        ry_pep = frac_theta_2_sin * rx + frac_theta_2_cos * ry - aep_offset_y
        pep.append((rx_pep + mx, ry_pep + my, p[2]))

    return aep, pep


def cmd_vel_new_point(gait, height, phase, aep, pep):
    num_legs = 6
    phase_norm = (phase % (2 * math.pi)) / (2 * math.pi)

    if gait == 1:
        swing_frac = 1.0 / num_legs
    elif gait == 2:
        swing_frac = 0.5
    else:
        _ensure_logger()
        _throttled.warn('gait_unknown_cmdvel', 'cmd_vel_new_point: unknown gait {} — returning default pose', gait)
        return [tuple(p) for p in aep]

    result = []
    for i in range(num_legs):
        if gait == 1:
            leg_phase_norm = (phase_norm - i * swing_frac) % 1.0
        elif gait == 2:
            leg_phase_norm = (phase_norm + (i % 2) * 0.5) % 1.0

        if leg_phase_norm < swing_frac:
            frac = leg_phase_norm / swing_frac
            x = pep[i][0] + (aep[i][0] - pep[i][0]) * frac
            y = pep[i][1] + (aep[i][1] - pep[i][1]) * frac
            z = aep[i][2] + height * math.sin(math.pi * frac)
        else:
            frac = (leg_phase_norm - swing_frac) / (1.0 - swing_frac)
            x = aep[i][0] + (pep[i][0] - aep[i][0]) * frac
            y = aep[i][1] + (pep[i][1] - aep[i][1]) * frac
            z = aep[i][2]

        result.append((x, y, z))

    return result
