import math

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .debug_utils import get_package_logger, get_throttled

_logger = None
_throttled = None
_unknown_servo_warned = set()
_unknown_joint_warned = set()
_flush_count = 0
_FLUSH_SUMMARY_INTERVAL = 100

_BUS_TO_J = {
    5:  ('coxa_joint_RF',  -1),
    3:  ('femur_joint_RF', -1),
    1:  ('tibia_joint_RF', -1),
    11: ('coxa_joint_RM',  -1),
    9:  ('femur_joint_RM', -1),
    7:  ('tibia_joint_RM', -1),
    17: ('coxa_joint_RR',  -1),
    15: ('femur_joint_RR', -1),
    13: ('tibia_joint_RR', -1),
    18: ('coxa_joint_LR',  -1),
    16: ('femur_joint_LR',  1),
    14: ('tibia_joint_LR',  1),
    12: ('coxa_joint_LM',  -1),
    10: ('femur_joint_LM',  1),
    8:  ('tibia_joint_LM',  1),
    6:  ('coxa_joint_LF',  -1),
    4:  ('femur_joint_LF',  1),
    2:  ('tibia_joint_LF',  1),
}

_MAX_RADIANS = math.radians(300)
_TICKS_HALF = 500
_VOLTAGE_MV = 7400

_JOINT_ID_TO_NAME = {
    1:  'coxa_joint_RF', 2:  'femur_joint_RF', 3:  'tibia_joint_RF',
    4:  'coxa_joint_RM', 5:  'femur_joint_RM', 6:  'tibia_joint_RM',
    7:  'coxa_joint_RR', 8:  'femur_joint_RR', 9:  'tibia_joint_RR',
    10: 'coxa_joint_LR', 11: 'femur_joint_LR', 12: 'tibia_joint_LR',
    13: 'coxa_joint_LM', 14: 'femur_joint_LM', 15: 'tibia_joint_LM',
    16: 'coxa_joint_LF', 17: 'femur_joint_LF', 18: 'tibia_joint_LF',
}

# The URDF tibia joint frame carries a fixed (pi/2 - 5deg) = 1.4835 rad pre-rotation
# (rpy z = -axis*(pi/2 - 5deg) in the leg xacro). The law-of-cosines IK returns the
# tibia angle in the same convention as the URDF joint axis, so the sim tibia angle
# = +(IK tibia angle + 1.4835) for every leg. Verified by FK: feet land exactly on
# the DEFAULT_POSE targets for all six legs.
_TIBIA_OFFSET = 1.4835
_TIBIA_JOINT_IDS = {3, 6, 9, 12, 15, 18}

_pub = None
_positions = {}
_joint_names = [name for _, (name, _) in sorted(_BUS_TO_J.items())]


def init_sim(node):
    global _pub, _logger, _throttled
    topic = '/joint_trajectory_controller/joint_trajectory'
    _pub = node.create_publisher(JointTrajectory, topic, 10)
    _logger = get_package_logger('sim_bridge')
    _throttled = get_throttled(_logger)
    _logger.info(f"Sim bridge initialized, publishing to {topic}")


def set_position(servo_id, pos, duration):
    servo_id = int(servo_id)
    pos_clamped = max(0, min(1000, int(pos)))
    if pos != pos_clamped and _throttled is not None:
        _throttled.warn(f'set_pos_clamp_{servo_id}', 'Sim bridge: servo {} position {} clamped to {}',
                        servo_id, pos, pos_clamped)
    pos = pos_clamped
    duration = max(0, int(duration))

    if servo_id not in _BUS_TO_J:
        if servo_id not in _unknown_servo_warned:
            _unknown_servo_warned.add(servo_id)
            if _logger is not None:
                _logger.warn(f"Sim bridge: unknown bus servo ID {servo_id} — command dropped")
        return
    joint_name, direction = _BUS_TO_J[servo_id]
    radians = direction * (pos - _TICKS_HALF) * _MAX_RADIANS / _TICKS_HALF
    _positions[joint_name] = radians


def set_sim_radians(joint_id, radians):
    if joint_id not in _JOINT_ID_TO_NAME:
        if joint_id not in _unknown_joint_warned:
            _unknown_joint_warned.add(joint_id)
            if _logger is not None:
                _logger.warn(f"Sim bridge: unknown joint ID {joint_id} — command dropped")
        return
    joint_name = _JOINT_ID_TO_NAME[joint_id]
    if joint_id in _TIBIA_JOINT_IDS:
        radians = float(radians) + _TIBIA_OFFSET
    _positions[joint_name] = float(radians)


def set_multi_position(data):
    for servo_id, pos, duration in data:
        set_position(servo_id, pos, duration)


def flush():
    global _flush_count
    if _pub is None:
        if _throttled is not None:
            _throttled.error('flush_no_pub', 'Sim bridge: _pub is None — bridge not initialized! Joint commands are being dropped.')
        return
    msg = JointTrajectory()
    msg.joint_names = _joint_names
    point = JointTrajectoryPoint()
    point.positions = [float(_positions.get(n, 0.0)) for n in _joint_names]
    point.time_from_start.sec = 0
    point.time_from_start.nanosec = 50000000
    msg.points = [point]
    _pub.publish(msg)

    _flush_count += 1
    if _flush_count % _FLUSH_SUMMARY_INTERVAL == 0:
        updated = [n for n in _joint_names if n in _positions]
        _logger.debug(f"Bridge flush OK ({_flush_count} cycles): {len(updated)}/{len(_joint_names)} joints active")


def read_vin(servo_id=1, count=100):
    return _VOLTAGE_MV


def read_pos(servo_id, count=100):
    if servo_id not in _BUS_TO_J:
        return 500
    name = _BUS_TO_J[servo_id][0]
    rad = _positions.get(name, 0.0)
    _, direction = _BUS_TO_J[servo_id]
    ticks = _TICKS_HALF + direction * rad * _TICKS_HALF / _MAX_RADIANS
    return int(max(0, min(1000, ticks)))


def read_position(servo_id, count=100):
    return read_pos(servo_id, count)


def stop(servo_id=None):
    pass
