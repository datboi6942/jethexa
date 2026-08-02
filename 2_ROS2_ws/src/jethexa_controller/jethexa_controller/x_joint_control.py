from copy import deepcopy
try:
    import jethexa_sdk.pwm_servo as pwm_servo
    import jethexa_sdk.serial_servo as serial_servo
except ImportError:
    pwm_servo = None
    serial_servo = None
from . import config
from .debug_utils import get_package_logger, get_throttled
import time

_logger = None
_throttled = None
_first_call = True


def _servo_config_to_ticks(joint_id, radians):
    servo = config.SERVOS[joint_id]
    center = servo['center']
    ticks = servo['ticks']
    max_radians = servo['max_radians']
    direction = servo['direction']
    offset = servo['offset']

    max_ticks = int(center + ticks / 2)
    min_ticks = int(center - ticks / 2)

    real_radians = direction * (offset + radians)
    if abs(real_radians) > abs(max_radians / 2):
        raise ValueError("Invalid radians {:.4f}".format(radians))

    pos = int((real_radians - (-max_radians / 2)) / max_radians * ticks + min_ticks)
    pos = pos if pos < max_ticks else max_ticks
    pos = pos if pos > min_ticks else min_ticks
    return servo['id'], pos, servo['type']


def set_joint(joint_id: int, radians: float, duration: float, joints_state: dict = None) -> dict:
    global _first_call, _logger, _throttled

    if _logger is None:
        _logger = get_package_logger('x_joint_control')
        _throttled = get_throttled(_logger)

    if _first_call:
        mode = "SIMULATE" if config.SIMULATE else "HARDWARE"
        _logger.info(f"Joint control active — {mode} mode")
        _first_call = False

    if joint_id not in config.SERVOS:
        raise ValueError("Invalid joint id %d" % joint_id)

    if config.SIMULATE:
        if joints_state is not None:
            joints_state[config.SERVOS[joint_id]['name']] = radians
        if serial_servo is not None:
            serial_servo.set_sim_radians(joint_id, radians)
        else:
            _throttled.error('sim_no_bridge', 'SIMULATE mode but serial_servo is None — bridge not patched')
        return joints_state

    servo_id, pos, servo_type = _servo_config_to_ticks(joint_id, radians)
    duration_ms = int(duration * 1000 + 0.5)

    if serial_servo is not None:
        if servo_type == config.ServoType.BUS:
            serial_servo.set_position(servo_id, pos, duration_ms)
        elif servo_type == config.ServoType.PWM:
            pwm_servos = pwm_servo.pwm_servo1, pwm_servo.pwm_servo2
            pwm_servos[servo_id - 1].set_position(pos, duration_ms)
        else:
            raise ValueError("Invalid servo type for joint %d" % joint_id)
    else:
        _throttled.error('hw_no_servo', 'HARDWARE mode but serial_servo is None — servo command dropped')

    if joints_state is not None:
        joints_state[config.SERVOS[joint_id]['name']] = radians
    return joints_state


def set_multi_joints(data, joints_state: dict = None) -> dict:
    global _first_call, _logger, _throttled

    if _logger is None:
        _logger = get_package_logger('x_joint_control')
        _throttled = get_throttled(_logger)

    if _first_call:
        mode = "SIMULATE" if config.SIMULATE else "HARDWARE"
        _logger.info(f"Joint control active — {mode} mode")
        _first_call = False

    servos_data = []
    pwm_count = 0
    new_joints_state = deepcopy(joints_state) if joints_state is not None else None
    for joint_id, radians, duration in data:
        if joint_id not in config.SERVOS:
            raise ValueError("Invalid joint id %d" % joint_id)

        if config.SIMULATE:
            if new_joints_state is not None:
                new_joints_state[config.SERVOS[joint_id]['name']] = radians
            if serial_servo is not None:
                serial_servo.set_sim_radians(joint_id, radians)
            else:
                _throttled.error('sim_no_bridge_multi', 'SIMULATE mode but serial_servo is None — bridge not patched')
            continue

        servo_id, pos, servo_type = _servo_config_to_ticks(joint_id, radians)

        if serial_servo is not None:
            if servo_type == config.ServoType.BUS:
                servos_data.append([servo_id, pos, int(duration * 1000)])
            elif servo_type == config.ServoType.PWM:
                pwm_servos = pwm_servo.pwm_servo1, pwm_servo.pwm_servo2
                pwm_servos[servo_id - 1].set_position(pos, duration)
                pwm_count += 1
            else:
                raise ValueError("Invalid servo type for joint %d" % joint_id)
        else:
            _throttled.error('hw_no_servo_multi', 'HARDWARE mode but serial_servo is None — servo commands dropped')

        if new_joints_state is not None:
            new_joints_state[config.SERVOS[joint_id]['name']] = radians

    if len(servos_data) > 0:
        serial_servo.set_multi_position(servos_data)

    return new_joints_state
