import rospy
import math
import sqlite3
from jethexa_sdk import serial_servo
from jethexa_controller import build_in_pose, kinematics_api


def load_actionset(file_path):
    with sqlite3.connect(file_path) as con:
        acts = con.execute("SELECT * FROM ActionGroup")
        return [act[1:] for act in acts]


def do_action(action):
    duration = action[0]
    for servo_id, pos in enumerate(action[1:]):
        serial_servo.set_position(servo_id + 1, pos, duration)
    return duration


def actionset_runner(controller, file_path, repeat):
    forever = False if repeat != 0 else True
    acts = load_actionset(file_path)

    while repeat > 0 or forever:
        for act in acts:
            yield act
        repeat = repeat - 1 if repeat > 0 else 0
