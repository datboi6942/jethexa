from copy import deepcopy
import jethexa_sdk.pwm_servo as pwm_servo
import jethexa_sdk.serial_servo as serial_servo
from .config import SERVOS, ServoType, SIMULATE
import time


def _servo_config_to_ticks(joint_id, radians):
    servo = SERVOS[joint_id]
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
    if joint_id not in SERVOS:
        raise ValueError("Invalid joint id %d" % joint_id)

    servo_id, pos, servo_type = _servo_config_to_ticks(joint_id, radians)
    duration_ms = int(duration * 1000 + 0.5)

    if not SIMULATE:
        if servo_type == ServoType.BUS:
            serial_servo.set_position(servo_id, pos, duration_ms)
        elif servo_type == ServoType.PWM:
            pwm_servos = pwm_servo.pwm_servo1, pwm_servo.pwm_servo2
            pwm_servos[servo_id - 1].set_position(pos, duration_ms)
        else:
            raise ValueError("Invalid servo type for joint %d" % joint_id)

    if joints_state is not None:
        joints_state[SERVOS[joint_id]['name']] = radians
    return joints_state


def set_multi_joints(data, joints_state: dict = None) -> dict:
    servos_data = []
    new_joints_state = deepcopy(joints_state) if joints_state is not None else None
    for joint_id, radians, duration in data:
        if joint_id not in SERVOS:
            raise ValueError("Invalid joint id %d" % joint_id)

        servo_id, pos, servo_type = _servo_config_to_ticks(joint_id, radians)

        if not SIMULATE:
            if servo_type == ServoType.BUS:
                servos_data.append([servo_id, pos, int(duration * 1000)])
            elif servo_type == ServoType.PWM:
                pwm_servos = pwm_servo.pwm_servo1, pwm_servo.pwm_servo2
                pwm_servos[servo_id - 1].set_position(pos, duration)
            else:
                raise ValueError("Invalid servo type for joint %d" % joint_id)

        if new_joints_state is not None:
            new_joints_state[SERVOS[joint_id]['name']] = radians

    if len(servos_data) > 0:
        serial_servo.set_multi_position(servos_data)

    return new_joints_state
