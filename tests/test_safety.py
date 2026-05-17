import numpy as np

from src.kinematics.dh_parameters import default_robot
from src.safety.safety_controller import SafetyController, SafetyStatus


def test_safety_rejects_joint_limit_violation(tmp_path):
    robot = default_robot()
    safety = SafetyController(robot=robot)
    command = robot.postures.home.copy()
    command[0] = 99.0
    decision = safety.validate_joint_command(command, source="test")
    assert not decision.accepted
    assert decision.status == SafetyStatus.LOCKED


def test_emergency_stop_rejects_command():
    robot = default_robot()
    safety = SafetyController(robot=robot)
    safety.emergency_stop()
    decision = safety.validate_joint_command(np.zeros(7), source="test")
    assert not decision.accepted
    assert decision.status == SafetyStatus.EMERGENCY_STOP

