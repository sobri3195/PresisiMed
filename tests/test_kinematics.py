import numpy as np

from src.kinematics.dh_parameters import default_robot
from src.kinematics.forward_kinematics import forward_kinematics
from src.kinematics.inverse_kinematics import inverse_kinematics


def test_forward_kinematics_returns_valid_transform():
    robot = default_robot()
    result = forward_kinematics(robot.postures.safe_standby, robot)
    assert result.end_effector.shape == (4, 4)
    assert np.allclose(result.end_effector[3], [0, 0, 0, 1])
    assert result.position[2] >= 0.0


def test_inverse_kinematics_reaches_existing_pose():
    robot = default_robot()
    target = forward_kinematics(robot.postures.calibration, robot).end_effector
    result = inverse_kinematics(target, robot.postures.safe_standby, robot, max_iterations=80)
    assert result.error_norm < 0.08

