"""Inverse kinematics with the analytical planner (no backend required).

Given a target frame in the world, find joint configurations that place
the robot's end effector link (``tool0``) there. The UR5 has up to eight
closed-form solutions;
some may be in self-collision (not checked by the analytical solver).
"""

from compas.geometry import Frame

from compas_fab.backends import AnalyticalKinematicsPlanner
from compas_fab.backends import UR5Kinematics
from compas_fab.robots import FrameTarget
from compas_fab.robots import RobotCellLibrary
from compas_fab.robots import TargetMode

# The analytical planner does not use geometry for collision checking.
robot_cell, robot_cell_state = RobotCellLibrary.ur5(load_geometry=False)

planner = AnalyticalKinematicsPlanner(UR5Kinematics())
planner.set_robot_cell(robot_cell)

# Define the target frame the robot's tool0 link should reach.
frame_WCF = Frame((0.381, 0.093, 0.382), (0.371, -0.292, -0.882), (0.113, 0.956, -0.269))
target = FrameTarget(frame_WCF, TargetMode.ROBOT)

# No tools involved, so the default start state is fine.
start_state = robot_cell.default_cell_state()

print("All analytical IK solutions for the target:")
for config in planner.iter_inverse_kinematics(target, start_state):
    print(config)
