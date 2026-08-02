import enum
import math


class ServoType(enum.Enum):
    BUS = 1
    PWM = 2


LEG_SERVO_SPECS = [
    (1,  'coxa_joint_RF',   5,  -1),
    (2,  'femur_joint_RF',  3,  -1),
    (3,  'tibia_joint_RF',  1,  -1),
    (4,  'coxa_joint_RM',   11, -1),
    (5,  'femur_joint_RM',  9,  -1),
    (6,  'tibia_joint_RM',  7,  -1),
    (7,  'coxa_joint_RR',   17, -1),
    (8,  'femur_joint_RR',  15, -1),
    (9,  'tibia_joint_RR',  13, -1),
    (10, 'coxa_joint_LR',   18, -1),
    (11, 'femur_joint_LR',  16, 1),
    (12, 'tibia_joint_LR',  14, 1),
    (13, 'coxa_joint_LM',   12, -1),
    (14, 'femur_joint_LM',  10, 1),
    (15, 'tibia_joint_LM',  8,  1),
    (16, 'coxa_joint_LF',   6,  -1),
    (17, 'femur_joint_LF',  4,  1),
    (18, 'tibia_joint_LF',  2,  1),
]

HEAD_SERVO_SPECS = [
    (19, 'head_pan_joint',  1, 1),
    (20, 'head_tilt_joint', 2, 1),
]

LEG_LIST = None, "LR", "LM", "LF", "RR", "RM", "RF"
SIMULATE = False


def get_simulate():
    return SIMULATE


def set_simulate(value):
    global SIMULATE
    SIMULATE = bool(value)


def _make_leg_servo(joint_id, name, bus_id, direction):
    return {
        'name': name,
        'id': bus_id,
        'center': 500,
        'ticks': 1000,
        'type': ServoType.BUS,
        'direction': direction,
        'max_radians': math.radians(300),
        'offset': math.radians(0),
    }


def _make_head_servo(joint_id, name, bus_id, direction):
    return {
        'name': name,
        'id': bus_id,
        'center': 1500,
        'ticks': 2000,
        'type': ServoType.PWM,
        'direction': direction,
        'max_radians': math.radians(180),
        'offset': math.radians(0),
    }


_servos = {}
for joint_id, name, bus_id, direction in LEG_SERVO_SPECS:
    _servos[joint_id] = _make_leg_servo(joint_id, name, bus_id, direction)
for joint_id, name, bus_id, direction in HEAD_SERVO_SPECS:
    _servos[joint_id] = _make_head_servo(joint_id, name, bus_id, direction)

SERVOS = _servos
