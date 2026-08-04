"""Collision-aware inverse kinematics with the PyBullet backend.

Examples 03 and 04 used the analytical solver, which is fast but ignores
collisions. Here we use the PyBullet backend instead: it loads the robot
geometry into an in-process physics engine, so the IK solution it returns
is guaranteed to be collision-free against the rest of the cell (here, a
floor). No ROS / Docker setup is required: PyBullet runs in-process.
"""

from compas.geometry import Frame

from compas_fab.backends import PyBulletClient
from compas_fab.backends import PyBulletPlanner
from compas_fab.robots import FrameTarget
from compas_fab.robots import RigidBodyLibrary
from compas_fab.robots import RobotCellLibrary
from compas_fab.robots import TargetMode

# "gui" opens a PyBullet window so you can see the cell; on a headless
# Linux machine it falls back to "direct" (no window) automatically.
with PyBulletClient("gui") as client:
    # Load the UR5 cell *with* geometry : PyBullet needs meshes to check
    # collisions (unlike the analytical examples, which skipped geometry).
    robot_cell, robot_cell_state = RobotCellLibrary.ur5()

    # Add a floor as a collision obstacle the robot must avoid.
    robot_cell.rigid_body_models["floor"] = RigidBodyLibrary.floor()
    robot_cell_state = robot_cell.default_cell_state()

    planner = PyBulletPlanner(client)
    planner.set_robot_cell(robot_cell)

    # The target frame the robot's tool0 link should reach, in the world frame.
    frame_WCF = Frame([0.3, 0.1, 0.5], [1, 0, 0], [0, 1, 0])
    target = FrameTarget(frame_WCF, TargetMode.ROBOT)

    # Solve IK; the returned configuration is collision-free for this cell.
    configuration = planner.inverse_kinematics(target, robot_cell_state)
    print("Collision-free IK solution:")
    print(configuration)

    # Verify by computing FK from the solved configuration -- it should
    # land back on the target frame we asked for.
    robot_cell_state.robot_configuration.merge(configuration)
    reached_frame = planner.forward_kinematics(robot_cell_state, TargetMode.ROBOT)
    print("\nFlange frame reached (should match the target):")
    print(reached_frame)

    input("\nObserve the result in the PyBullet window, then press Enter to exit...")
