"""Forward kinematics with the analytical planner (no backend required).

Given a set of joint values, compute where the robot's end effector link
(``tool0``) ends up in the world coordinate frame, using the closed-form
UR5 solver.
"""

from compas_robots import Configuration

from compas_fab.backends import AnalyticalKinematicsPlanner
from compas_fab.backends import UR5Kinematics
from compas_fab.robots import RobotCellLibrary
from compas_fab.robots import TargetMode

# The analytical planner does not use geometry for collision checking.
robot_cell, robot_cell_state = RobotCellLibrary.ur5(load_geometry=False)

# The kinematics solver must match the robot.
planner = AnalyticalKinematicsPlanner(UR5Kinematics())
planner.set_robot_cell(robot_cell)

# Pick a configuration (one value per revolute joint, in radians).
configuration = Configuration.from_revolute_values([0.0, 4.8, 1.5, 1.1, 1.9, 3.1])
robot_cell_state.robot_configuration = configuration

# Solve forward kinematics for the end effector link. TargetMode.ROBOT means
# the frame is reported at the planner coordinate frame (PCF), i.e. `tool0`.
frame_WCF = planner.forward_kinematics(robot_cell_state, TargetMode.ROBOT)

print("Robot tool0 frame in the world coordinate system:")
print(frame_WCF)
