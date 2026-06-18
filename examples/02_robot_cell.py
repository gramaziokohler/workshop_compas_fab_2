"""Load a robot cell from the built-in library and inspect it.

A `RobotCell` bundles the robot model together with any tools and rigid
bodies; a `RobotCellState` carries the configuration (joint values) and
which tools / workpieces are attached where. No backend is required.
"""

from compas_fab.robots import RobotCellLibrary

# Load the UR5 robot cell (and its default state).
# Skip the geometry for a quick, lightweight load.
robot_cell, robot_cell_state = RobotCellLibrary.ur5(load_geometry=False)

robot_model = robot_cell.robot_model

print(f"Robot model: {robot_model.name}")
print(f"Tools in cell: {list(robot_cell.tool_models.keys())}")
print(f"Rigid bodies in cell: {list(robot_cell.rigid_body_models.keys())}")

print("\nConfigurable joints:")
for joint in robot_model.get_configurable_joints():
    print(f"  - {joint.name} ({joint.type})")

print("\nDefault configuration:")
print(robot_cell_state.robot_configuration)
