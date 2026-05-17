from src.kinematics.dh_parameters import default_robot
from src.safety.safety_controller import SafetyController
from src.trajectory.trajectory_planner import TrajectoryPlanner


def test_trajectory_planner_accepts_safe_short_motion():
    robot = default_robot()
    safety = SafetyController(robot=robot)
    planner = TrajectoryPlanner(robot, safety)
    start = robot.postures.safe_standby
    goal = robot.clamp(start + [0.02, 0.01, 0.0, -0.01, 0.0, 0.01, 0.0])
    trajectory = planner.plan_joint_trajectory(start, goal, duration=2.0, steps=20)
    assert trajectory.accepted
    assert len(trajectory.points) == 20

