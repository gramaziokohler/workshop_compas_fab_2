# Robotic Fabrication Planning with COMPAS FAB 2.0

*A workshop companion — from the COMPAS framework to collision-free motion planning across six backend configurations.*

Based on the COMPAS FAB 2.0 launch workshop (18 June 2026), organized within the EIC Pathfinder challenge on digital fabrication, computational design, and robotic construction. Instructor: Gonzalo Casas, Gramazio Kohler Research, ETH Zurich.

---

## How to read this document

This is a written, restructured version of a workshop. It follows the same arc the session took: framework, then core library, then robotic planning, then execution and orchestration, but reorganized so it reads as a coherent tutorial rather than a transcript.

Code is shown as excerpts with explanation rather than full listings. The complete, runnable scripts live in the workshop repository, and the official `compas_fab` documentation has many more examples than we can fit here. Wherever a topic has a fuller treatment online, there is a pointer to it.

- **Workshop repository:** https://github.com/gramaziokohler/workshop_compas_fab_2
- **COMPAS FAB documentation:** https://compas.dev/compas_fab/latest/
- **COMPAS FAB source:** https://github.com/compas-dev/compas_fab/
- **COMPAS framework:** https://compas.dev/

A note on versions: this material reflects COMPAS FAB 2.0 (specifically 2.0.1, the launch release). COMPAS FAB is the oldest COMPAS extension, roughly eight years old, but 2.0 is a ground-up rework of the data model and planning API. Things you may remember from earlier versions are likely to have changed, and in most cases that is a simplification.

---

## Chapter 1 — The COMPAS framework

Before any robots, it helps to understand the framework that COMPAS FAB is built on, because the design decisions in FAB are inherited from it.

### Why COMPAS exists

Two ideas drive the entire COMPAS ecosystem.

The first is **computational design**: moving away from drawing geometry by hand and toward writing code that *generates* geometry. The shift matters because generated geometry carries meaning. When you write code that produces a wall, the result is not an anonymous collection of lines and meshes — it still knows it is a wall. That preserved design intent, encoded in the data model, is what later makes direct transformations to fabrication possible: there is no loss of semantics between design and machine. Add sensing into the loop and you can close the cycle — adjusting the design on the fly, or adapting to the real tolerances of fabrication.

The second is **interdisciplinarity**. Real fabrication projects pull together computer scientists, roboticists, architects, and structural engineers, and these people do not use the same software — or even the same words for the same things. Exchange between tools usually falls back to dumb geometry formats, forcing endless re-modeling and rebuilding. COMPAS is designed to ease that back-and-forth by providing a shared vocabulary and shared building blocks for describing the design-to-build process.

In one sentence: COMPAS is an open-source Python framework for research and collaboration in architecture, engineering, and construction (AEC), built to give people who design and build a common language.

### Four principles

COMPAS is guided by four principles, and they are not incidental, they explain most of the API choices you will meet later.

**Open source.** The framework is MIT-licensed throughout. That is a deliberately permissive choice: use it for research or commercial work, no obligation to open-source your own derivative work, only a disclaimer of liability.

**CAD-agnostic.** COMPAS runs anywhere there is a Python interpreter. There are deep integrations into Rhino and Grasshopper, plus Blender, the COMPAS Viewer for the desktop, and COMPAS Three.js for the web. If a host has no Python, you can embed one. For the user, this means COMPAS data is reachable from essentially any environment.

**Data-centric.** COMPAS has a geometry kernel, but the deeper focus is on *data*, not just geometry. Even geometry classes carry attribute containers at every level. Concretely, this shows up as a serialization mechanism: any COMPAS object can be converted to a JSON file, saved, sent over the network, and reopened elsewhere, including in a different CAD environment. (Try to serialize a raw Rhino mesh and you generally cannot; COMPAS gives you that for free.)

**Transparent.** Two senses. Technically transparent, because the source is open and you can read or change it. And institutionally transparent: since 2023 the framework has been stewarded by the non-profit **COMPAS Association**, which manages releases and guarantees the framework stays open regardless of any single funder's horizon. The association runs under Swiss association law, holds a yearly general assembly, and anyone can join, vote, or stand for the board.

### Three features

Tied to those principles are three concrete capabilities: a **geometry-processing kernel** that works independently of any CAD; a **focus on data**: serialization, attribution, and enough semantics to make design-to-fabrication hold together; and **CAD independence** as a runtime fact, not just an aspiration.

COMPAS supports Python 3.9 onward. (The latest LTS version of COMPAS core still runs on IronPython 2.7 inside Rhino 7, but the extensions are dropping it, and so is the next core release; Rhino 8 has moved to Python 3.) Python was chosen partly because its community is huge and its barrier to entry is low, it stays approachable for people new to coding, and partly because it lets COMPAS pull together heavy non-Python tools like OpenCascade for geometry behind a coherent interface.

### One data model, many front-ends

The clearest demonstration of CAD-agnosticism is that the same few lines of code load and display a mesh identically in Rhino, in Blender, and in any other supported environment:

```python
import compas
from compas.scene import Scene
from compas.datastructures import Mesh

mesh = Mesh.from_obj(compas.get("hypar.obj"))
scene = Scene()
scene.add(mesh)
scene.draw()
```

The data model is the constant; the front-end is swappable. And because any object serializes to a file, you can dump your objects into a session file in one tool and load them in another. One data model, multiple front-ends.

### The ecosystem

COMPAS is a core library plus a large set of extensions. Geometry kernels and CAD bindings plug into the core; on top sit domain extensions for specific needs. A partial map: `compas_fab` (robotic planning) and `compas_rrc` (robotic execution); `compas_timber`, `compas_ifc`, `compas_slicer`; structural and form-finding tools like `compas_fd`, `compas_cem`, `compas_tna`, `compas_fea2`; plus utility layers such as `compas_pb` for efficient binary data exchange and the web-visualization stack that needs no CAD bindings. You can always write your own, extensions are just plugin packages. The framework is also taught at ETH at the master's level as a first-year programming class for architects, so familiarity with it is spreading.

> **Cross-reference.** The framework itself is documented at https://compas.dev/. COMPAS FAB specifically builds on COMPAS and on COMPAS Robots: the `RobotModel`, kinematic chain, and URDF loaders all come from `compas_robots`, and `compas_fab` adds planning, execution, and CAD bindings on top.

---

## Chapter 2 — COMPAS Core, the parts FAB relies on

You do not need all of COMPAS Core to do robotics, but a few pieces are load-bearing for everything that follows.

### Geometry: the same primitives, without the CAD

COMPAS Core provides the geometry you would expect — points, vectors, lines, planes, circles, polylines, polygons; transformations (translation, rotation, scale, reflection, projection, shear); and shapes (box, sphere, polyhedron, torus, cone, capsule). The headline is that it is all available independently of any CAD: the same operations run in Rhino, in Blender, or on the command line.

### Frames and transformations

For robotics, **frames** and **transformations** are the fundamental objects.

A `Frame` is COMPAS's equivalent of a Rhino plane, but more precise in its terminology. It is defined by a base point and two orthonormal base vectors (the x-axis and y-axis), which together fix the normal (z-axis). A frame therefore describes both a location and a full orientation in a right-handed Cartesian coordinate system. (COMPAS also has a `Plane`, which is the looser mathematical object with no fixed orientation about its normal: not what you want for a robot pose).

Robotics, at bottom, is the business of transforming frames into other frames. You rarely call transformations directly in FAB, but they are running underneath every kinematics call.

### The core data structures

Three data structures recur throughout COMPAS, and they are conceptually related, each is a network with custom attributes at every level:

- **`Graph`**: a network of nodes connected by *directed* edges (a half-edge structure). Custom attributes at the graph, node, and edge level. Interoperates with NetworkX.
- **`Mesh`**: a CAD-agnostic half-edge data structure supporting n-sided polygonal faces, open or closed surfaces, with custom attributes at the mesh, vertex, edge, and face level. It is a topological data structure, not merely a bag of triangles.
- **`VolMesh`**: a network of cells, a half-*face* structure, for volumetric models.

The recurring point: these are not just geometry containers. The HiLo roof cable-net, for example, was fundamentally a single mesh, but one heavily annotated with fabrication data,  constraints, anchor flags, sag values, force components, ring types, attached per vertex. The mesh *was* the model. That ability to carry meaning alongside shape is exactly the data-centricity from Chapter 1, and it is what lets a design travel all the way to the machine.

---

## Chapter 3 — Setup

This chapter collects the installation path and the problems that came up during the workshop, so a future reader can get a working environment without re-discovering each snag. You can install into Rhino 8, into a standalone Python environment, or both — the workshop did both, since anything that runs in Grasshopper is just wrapped Python that also runs standalone.

> **Cross-reference.** The canonical, maintained instructions are at https://compas.dev/compas_fab/latest/installation/. Use this chapter for the workshop's hard-won troubleshooting; use the docs for the authoritative steps.

### Rhino 8

1. Open Rhino 8 and open the Package Manager (type `PackageManager` at the command line).
2. Search for `compas_fab` and install version `2.0.1`.
3. Restart Rhino.

In the repository, example `00_install.ghx` is just a thin wrapper around the same step, using Rhino's `# r:` requirement syntax (`# r: compas_fab>=2`) so the install happens in an isolated environment rather than polluting your other scripts. Open it, give it a moment, and you should see the installed version reported. Every Grasshopper component is similarly transparent: select any component and you can read the Python code that does exactly what the component does.

### Standalone Python

The workshop used [`uv`](https://docs.astral.sh/uv/) for the virtual environment, chosen for speed. Install `uv` first if you do not have it.

On Windows:

```bash
powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 | iex"
```

On macOS / Linux:

```bash
curl -Ls https://astral.sh/uv/install.sh | sh
```

Then, in the repository folder, create and activate an environment and install the package. 

On Windows:

```bash
uv venv --python 3.12
.venv\Scripts\activate
uv pip install compas_fab~=2.0
```

On Mac:

```bash
uv venv --python 3.12
source .venv/bin/activate
uv pip install compas_fab~=2.0
```

Verify with the hello-world script (Chapter 4). In VS Code, make sure you select the new `.venv` interpreter: click the Python version in the bottom-left corner and pick the one from `.venv`, before pressing Run.

### PyBullet (optional backend)

The PyBullet backend is optional but very useful for in-process collision checking. It is the most difficult to install dependency, because of how the upstream library is distributed rather than anything in COMPAS.

```bash
uv pip install pybullet
```

On **macOS**, PyBullet may fail to build unless you pass a compiler flag:

```bash
CFLAGS="-fno-define-target-os-macros" uv pip install pybullet
```

On **Windows**, you may need the Microsoft Visual C++ redistributable / build tools — specifically the "Desktop development with C++" workload. It is a large, one-off install (it is just a compiler, and it helps other tools too), but if you would rather not, leave PyBullet aside: it is genuinely optional, and the analytical backend needs none of this.

Inside Rhino/Grasshopper, example `11_install_optionals.ghx` attempts the PyBullet install for you, with the platform-specific flags baked in. Installing PyBullet *outside* Rhino is considerably less painful than inside it, so prefer the standalone route when you can.

### PyRoKI (optional, unreleased backend)

PyRoKI provides differentiable numerical IK on JAX. It works with arbitrary
COMPAS robot models, redundant arms and external axes, and includes
collision-aware IK without ROS or a separate service. The first query compiles
the optimization problem; keeping the planner alive and feeding each result
back as the next start state makes subsequent warm-start solves inexpensive.

The integration is not released yet. For a reproducible workshop environment,
install the exact COMPAS FAB revision used to prepare this example:

```bash
uv pip install "compas_fab[pyroki] @ git+https://github.com/compas-dev/compas_fab.git@4ab25f93f3f967869ecb17b3113950f7f81a7ff1"
```

This installs PyRoKI from the upstream commit pinned by COMPAS FAB. Python 3.10
or newer is required; the workshop environment uses Python 3.12. Once the
backend ships in a COMPAS FAB release, the normal install becomes
`uv pip install "compas_fab[pyroki]"`.

### Troubleshooting notes from the session

These are the specific issues that came up live and how they were resolved.

**VS Code "Code Runner" hijacking the Run button.** If pressing Run launches the wrong Python (not your `uv` environment) or behaves strangely — output jumping to the wrong terminal, the script not picking up `compas_fab` — the culprit is usually the outdated *Code Runner* extension. Uninstall it. As a reliable fallback, run scripts explicitly from an activated terminal:

```bash
uv run examples/01_hello_world.py
```

**Wrong project root in VS Code.** VS Code uses the open folder as the root for interpreter resolution. If things misbehave, close the folder entirely and reopen *the workshop folder directly* (File → Open Folder), then recreate the `.venv` in that location.

**macOS Rosetta mode breaking the install.** On Apple Silicon, if you are running Rhino under Rosetta (for example because another plugin like Karamba requires it), the `cryptography` dependency can fail to build because recent versions dropped support for the older non-ARM64 architecture. Pin the previous version in the install line, before `compas_fab`:

```text
# r: cryptography==48, compas_fab>=2
```

If Rhino has already marked the environment "corrupted," it has dropped a marker file. Open the script editor (it behaves like VS Code — `Cmd+Shift+P` opens the palette), run `shell python`, then `open .` to reveal the environment folder in Finder, and delete the offending file under the site-packages-style location. Alternatively, change the environment name in the install line (e.g. append `_3`) to force a clean rebuild without restarting Rhino. The longer-term fix is to disable Rosetta emulation where you can — though note that ecosystem support for Rosetta is being dropped, so some plugins are a "win some, lose some" trade-off.

**PowerShell activation friction on Windows.** PowerShell's execution policy makes `activate` awkward. Switch VS Code's default terminal to Command Prompt: `Ctrl+Shift+P` → "Terminal: Select Default Profile" → Command Prompt, then close the old PowerShell terminals (they would otherwise be reused with the wrong shell).

**Environment "corrupted" in Grasshopper generally.** Rhino is particular about restarts. Close and reopen Rhino after install. If it still complains, the marker-file deletion or environment-rename tricks above usually clear it.

---

## Chapter 4 — COMPAS FAB: the data model

This is the heart of the workshop. COMPAS FAB 2.0 is built on a small, backend-agnostic data model: you describe *what* you want, and then any backend can execute it. Get these few types straight and everything else falls into place.

### Stateless planning: the central idea

The biggest change in 2.0 is **stateless planning**. It sounds abstract; it just means that a planning call does what you naively expect it to.

In the old world (and in ROS itself), the planner keeps its own planning-scene state. If you were driving it from Grasshopper, you had to know the invisible state of that scene to interact with it correctly, which led to fragile code. In 2.0 that is gone. You define your scene, you say "plan this," and you get the result. How the other side of the equation, the part you do not see, is kept up to date is handled internally and is no longer your problem.

### `RobotCell`: what exists

A `RobotCell` is the workspace. It bundles:

- a **robot model**: the kinematic chain (or chains for multi-robot systems),
- any **tools** attached to the robot's flanges, and
- any **rigid bodies**: workpieces, fixtures, the table the robot stands on, collision meshes, bricks or timber being assembled, pipes representing material deposition in 3D printing, etc.

A crucial simplification: **tools are themselves robot models.** A kinematic gripper is just another robot. So a robot cell is, structurally, one main robot model plus *n* additional robot models acting as tools, plus the rigid bodies. Attaching a tool effectively creates a larger combined robot.

The cell has **no state**. It describes what is in the scene, in a default pose. This explicit `RobotCell` was missing in the previous version of COMPAS FAB: you had to build the equivalent by hand, which was a lot of work.

The `RobotCellLibrary` ships ready-to-use cells for prototyping. Loading one returns the cell *and* its default state:

```python
from compas_fab.robots import RobotCellLibrary

# Skip the geometry for a quick, lightweight load.
robot_cell, robot_cell_state = RobotCellLibrary.ur5(load_geometry=False)

robot_model = robot_cell.robot_model
print(f"Robot model: {robot_model.name}")
print(f"Tools in cell: {list(robot_cell.tool_models.keys())}")
print(f"Rigid bodies in cell: {list(robot_cell.rigid_body_models.keys())}")
```

The built-in library is small for now, but expanding. More importantly, you are never limited to the library: **any robot you can describe in a URDF will work** (more on that in Chapter 5).

### `RobotCellState`: where everything is

A `RobotCellState` is a snapshot of the cell at one moment: the robot's joint `Configuration`, which tools and bodies are attached where, and their poses.

The concept is simple:

> A **cell** tells you *what exists*. A **state** tells you *where everything is*. You plan **from** a state and **to** a state (or to a target).

You can mutate state freely between planning calls -attach a tool, change the configuration- and pass the new state into the next call. This is what "stateless planning" provides: the state is an explicit value you hold and pass around, not a hidden thing living inside the planner.

### Targets and waypoints: where you want to go

A `Target` specifies a single goal pose. The variants of targets you will use most:

- **`FrameTarget`**: a full Cartesian pose for the tool or the robot's end effector link. The simplest and most common.
- **`PointAxisTarget`**: a point plus an axis, leaving the rotation *around* that axis free. Ideal for drilling, milling, or 3D printing, where you do not care how the tool is spun about its own axis.
- **`ConfigurationTarget`**: joint values directly, for when you already know the configuration you want to reach.
- **`ConstraintSetTarget`**: region- or constraint-based targets.

A `Waypoints` is a sequence of targets to follow for Cartesian motion — `FrameWaypoints` or `PointAxisWaypoints`. Use these when you want the robot to trace a specific path (a line, a curve discretized into frames) rather than find its own way.

### Target modes: where is "here" measured?

A target says "go here," but *here* relative to what: the robot's end effector link, the tip of the attached tool, or the workpiece the tool is holding? `TargetMode` makes this explicit, and it connects to the standard coordinate-frame hierarchy (World → Robot → Tool0 → Tool → Object):

- **`TargetMode.ROBOT`**: the target is at the robot's planner coordinate frame (PCF), typically the `tool0` link.
- **`TargetMode.TOOL`**: the target is the tool's coordinate frame (TCF); the planner works out the corresponding PCF pose. The tool is aligned so that its working direction — the z-axis of its TCF — runs along the target's z-axis.
- **`TargetMode.WORKPIECE`**: the target is on the attached workpiece; the planner accounts for both the tool and the workpiece grasp frame.

```python
from compas_fab.robots import FrameTarget, TargetMode
from compas.geometry import Frame

frame = Frame([0.3, 0.1, 0.5], [1, 0, 0], [0, 1, 0])
target = FrameTarget(frame, TargetMode.TOOL)
```

### Putting it together

A typical planning call is just four types: a **cell**, a **state**, a **target**, and a **planner**.

```python
# 1. Define what exists
cell, state = RobotCellLibrary.ur5()

# 2. Define where you want to go
target = FrameTarget(Frame([0.3, 0.1, 0.5], [1, 0, 0], [0, 1, 0]),
                     TargetMode.ROBOT)

# 3. Pick a backend and ask it
# config = planner.inverse_kinematics(target, state)
```

That third line -choosing the backend- is the subject of Chapter 6. The cell, state, and target above stay the same no matter which backend you pick.

> **Cross-reference.** The data model has its own page in the docs, with more detail and runnable snippets: https://compas.dev/compas_fab/latest/concepts/.

---

## Chapter 5 — Kinematics, the building blocks

Everything a robot planner does is built on kinematics. Once forward and inverse kinematics are clear, motion planning is mostly composition.

### Robot models, URDF, and configurations

A `RobotModel` is fundamentally a tree of **links** and **joints**. It comes from `compas_robots` and is described in **URDF**, a format that originated in ROS and has become a de facto standard for describing robots (The name has nothing to do with the Universal Robots brand). Alongside the URDF, you usually need an **SRDF**, also from the ROS world, which describes the robot's *semantics* (planning groups and the like). The happy consequence is that open-source repositories of URDF/SRDF models already exist, so you can often rely on a description being available.

A robot is posed by its **`Configuration`**: a list of joint values. For a typical 6-axis industrial robot these are six revolute joints, and the values are angles **in radians**, not degrees — a common source of confusion. You rarely type these by hand; in Grasshopper a "Robot Configuration" component generates sliders automatically from the cell's joints.

### Forward kinematics

Forward kinematics (FK) is the easy direction: given a configuration, where does the end effector link (or any other link) end up in the world? It is a deterministic stack of transformations and is fast to solve for serial manipulators.

```python
from compas_robots import Configuration
from compas_fab.backends import AnalyticalKinematicsPlanner, UR5Kinematics
from compas_fab.robots import RobotCellLibrary, TargetMode

robot_cell, robot_cell_state = RobotCellLibrary.ur5(load_geometry=False)

# The kinematics solver must match the robot.
planner = AnalyticalKinematicsPlanner(UR5Kinematics())
planner.set_robot_cell(robot_cell)

# One value per revolute joint, in radians.
configuration = Configuration.from_revolute_values([0.0, 4.8, 1.5, 1.1, 1.9, 3.1])
robot_cell_state.robot_configuration = configuration

frame_WCF = planner.forward_kinematics(robot_cell_state, TargetMode.ROBOT)
print(frame_WCF)  # the tool0 frame in the world coordinate system
```

FK is a translation from joint space (configuration) to cartesian space (a frame).

### Inverse kinematics

Inverse kinematics (IK) is the other direction and the harder one: given a target frame, what joint values place the end effector link there? There is no single function that works for all robots: the computation depends on the kinematic structure. There is also no unique solution, each target frame can be reached by multiple joint configurations. COMPAS FAB provides access to solvers for most kinematic structures. When it comes to choosing a solver, there are two fundamentally different approaches:

**Analytical (closed-form).**
- *Pros:* very fast; deterministic; needs no initial guess; computes **all** solutions for a request and can prove when **none** exists.
- *Cons:* deriving the equations is difficult or tedious; the derivation differs per kinematic structure; only works for non-redundant robots (a 7-axis arm like the Franka Panda would require discretizing one joint and solving the rest).

**Numerical (iterative).**
- *Pros:* works on almost any robot, from simple arms to highly redundant lab setups.
- *Cons:* returns one solution at a time; slower; and a timeout does **not** prove there is no solution — it may just have run out of time.

COMPAS FAB supports both, in different planners. The example below uses the analytical UR5 solver, which returns every closed-form solution (the UR5 has up to eight; note the analytical solver does not check for self-collision, so some may be infeasible):

```python
from compas.geometry import Frame
from compas_fab.backends import AnalyticalKinematicsPlanner, UR5Kinematics
from compas_fab.robots import FrameTarget, RobotCellLibrary, TargetMode

robot_cell, robot_cell_state = RobotCellLibrary.ur5(load_geometry=False)
planner = AnalyticalKinematicsPlanner(UR5Kinematics())
planner.set_robot_cell(robot_cell)

frame_WCF = Frame((0.381, 0.093, 0.382), (0.371, -0.292, -0.882), (0.113, 0.956, -0.269))
target = FrameTarget(frame_WCF, TargetMode.ROBOT)
start_state = robot_cell.default_cell_state()

for config in planner.iter_inverse_kinematics(target, start_state):
    print(config)
```

A practical detail about the **start state**: passing a non-default start state hints the solver toward the solution closest to it. With the default zero state, the planner is free to return any configuration; give it a meaningful starting pose and you get the nearest solution, which is usually what you want for continuous motion.

### Bring your own robot

The single most important takeaway from this chapter: **the building blocks are independent of robot and planner.** Swap a UR10 for an ABB, KUKA, Stäubli, or a custom arm, and the FK/IK code stays the same as long as you can plug in a planner that knows how to resolve that robot. To use a robot outside the library, you load its cell from disk by pointing at its URDF, SRDF, and mesh folder (the conventions follow ROS package layout, which is also exactly what the library does internally).

If you are defining an analytical solver yourself, the in-memory solvers use one of two parameter conventions: **DH parameters** (a compact description of the kinematic structure) or, for ABB-style robots, **pivot-point parameters**. With those you can define any robot and any solver for these cases.

### A known annoyance: `flange` vs. `tool0`

A wrinkle worth flagging, because it confuses everyone. A ROS-Industrial robot description ends in *two* coincident links: `flange`, whose **x**-axis points away from the arm, and `tool0`, whose **z**-axis does. They sit at the same point and differ by a fixed rotation. The UR5 in the library has both, and you can see the rotation in its URDF as the origin of the `flange-tool0` joint.

COMPAS FAB plans at `tool0`: it is the end effector link of the planning groups in `RobotCellLibrary`, and it is the frame `TargetMode.ROBOT` refers to. So the axis pointing out of the robot is z — the same convention you would want for a tool. The x-outward convention belongs to `flange`, and the COMPAS team deliberately left the models as ROS ships them so that planning stays consistent with the wider ROS ecosystem.

Two long-standing sources of confusion around this were fixed in **COMPAS FAB 2.1**, and are worth knowing about if you are reading older code or still on 2.0.x:

- **Tool mounting.** The tools in `ToolLibrary` used to be modelled along their own x-axis, so attaching one to a z-outward `tool0` needed a compensating rotation, passed as the `attachment_frame` of the tool state: each of the library's own cells carried one. Since 2.1 those tools mount along **+z** and attach with an identity frame. If you carry a compensating rotation from an older definition, take it out; it now rotates the tool twice, silently. Same story for `TargetMode.TOOL` targets: the tool's TCF now states the working direction with its z-axis, where its x-axis used to, so a tool-mode target authored against 2.0.x points the tool sideways under 2.1.
- **Analytical vs. numerical solvers.** They used to report different flange orientations for the same robot. The DH chain of the analytical UR solvers ends at `flange`, the model ends at `tool0`, and the rotation between them (the solver's `flange_frame`) was documented but never actually applied, so the analytical planner was a fixed rotation out from the robot model, from PyBullet, and from MoveIt. Since 2.1 it is applied: analytical FK agrees with the model to 1e-10, and the same target frame means the same thing to every backend.

> ROS-Industrial proposed a standarized set of coordinate frames for industrial robots in [REP-199](https://gavanderhoorn.github.io/rep/rep-0199.html). While the REP is not formally adopted, it is widely used in ROS and MoveIt. In this document, `tool0`is defined as exactly as "match exactly an all-zeros TCP as defined by the robot controller". Some robots define a `flange` link, which is theoretically the frame that should be used to attach end-effector models to the main kinematic chain of a ROS robot model.

> **Cross-reference.** The underlying `RobotModel`, `Configuration`, `Joint`, and `Link` types are documented in `compas_robots`: https://compas.dev/compas_robots/latest/.

---

## Chapter 6 — Choosing a backend

Once you prepare your robot cell, you need to select a planner backend and the rest of your code stays the same. The development version covered by this update supports six backend configurations, each with different capabilities and trade-offs. Swapping the analytical planner for PyRoKI or PyBullet, or PyBullet for ROS/MoveIt, is a matter of changing one object and re-wiring the planner input.

The six configurations form a spectrum, and the right choice is a trade-off between *quick and easy with a minimal feature set* and *feature-complete with more setup and a slight performance cost*.

| Backend | What it does | Setup |
|---|---|---|
| **Analytical IK** | Closed-form IK in pure Python for UR, Stäubli, ABB, etc. In-process, fast, no collision checking. | None |
| **PyRoKI** | Differentiable numerical IK for arbitrary and redundant robots, with approximate collision avoidance and fast warm starts. | Pinned Git revision above; Python ≥ 3.10 |
| **Analytical IK + PyBullet** | Analytical IK with PyBullet collision checking. | `uv pip install pybullet` |
| **PyBullet** | Numerical IK, collision checking, and motion planning, all in-process. | `uv pip install pybullet` |
| **ROS 1 + MoveIt 1** | Full motion planning over ROS bridge (legacy). | Docker or local ROS |
| **ROS 2 + MoveIt 2** | Full motion planning over ROS bridge (current). | Docker or local ROS |

How to think about picking one:

- **Just need IK on a supported six-axis arm?** Analytical. It drops in, it works, it needs nothing.
- **Need numerical IK for a redundant or custom robot, or fast repeated warm-start solves?** PyRoKI.
- **Need IK with collision checking, but no Docker?** PyRoKI, Analytical + PyBullet, or full PyBullet.
- **Need full motion planning, free-space, cartesian, collision avoidance, configurable algorithms?** ROS + MoveIt. Most feature-complete, at the price of a more involved setup and a small performance penalty from the network round-trips.

For a great many real applications, straightforward pick-and-place, where analytical IK is enough, you never need to leave the simplest backend.

### Collision-aware IK with PyBullet

Examples 03 and 04 used the analytical solver, which is fast but ignores collisions. The PyBullet backend loads the robot geometry into an in-process physics engine, so the IK solution it returns is guaranteed collision-free against the rest of the cell — and it needs no ROS or Docker.

```python
from compas.geometry import Frame
from compas_fab.backends import PyBulletClient, PyBulletPlanner
from compas_fab.robots import FrameTarget, RigidBodyLibrary, RobotCellLibrary, TargetMode

# "gui" opens a PyBullet window; on a headless machine it falls back to "direct".
with PyBulletClient("gui") as client:
    # Load the UR5 cell *with* geometry — PyBullet needs meshes to check collisions.
    robot_cell, robot_cell_state = RobotCellLibrary.ur5()

    # Add a floor as a collision obstacle the robot must avoid.
    robot_cell.rigid_body_models["floor"] = RigidBodyLibrary.floor()
    robot_cell_state = robot_cell.default_cell_state()

    planner = PyBulletPlanner(client)
    planner.set_robot_cell(robot_cell)

    target = FrameTarget(Frame([0.3, 0.1, 0.5], [1, 0, 0], [0, 1, 0]), TargetMode.ROBOT)

    configuration = planner.inverse_kinematics(target, robot_cell_state)
    print("Collision-free IK solution:", configuration)

    # Verify: FK from the solved configuration should land back on the target.
    robot_cell_state.robot_configuration.merge(configuration)
    reached = planner.forward_kinematics(robot_cell_state, TargetMode.ROBOT)
    print("Reached frame:", reached)
```

Notice the shape is identical to the analytical examples: load a cell, make a planner, call `inverse_kinematics` and `forward_kinematics`. Only the planner changed, and the cell now loads with geometry because collision checking needs meshes. Adding the floor is as simple as inserting a rigid body into the cell; from then on every solve respects it.

### Differentiable collision-aware IK with PyRoKI

PyRoKI also runs in-process, but solves IK as a differentiable optimization
problem. This makes it useful for robots without an analytical solver and for
continuous design or servo loops. Collision constraints are enabled by
default. Robot meshes are approximated by fitted capsules and stationary world
geometry by boxes, which keeps the objective differentiable and quick to
evaluate. Use PyBullet or MoveIt to validate safety-critical results against
higher-fidelity collision geometry.

Example `05b_pyroki_collision_aware_ik.py` places a box directly at the elbow
of a seven-axis Panda while preserving the arm's original end-effector pose.
The starting state collides; the redundant arm can change posture to satisfy
both the pose target and the collision constraints:

```python
from compas.datastructures import Mesh
from compas.geometry import Box
from compas_fab.backends import CollisionCheckError, PyRokiPlanner
from compas_fab.robots import FrameTarget, RigidBody, RigidBodyState
from compas_fab.robots import RobotCellLibrary, TargetMode

robot_cell, state = RobotCellLibrary.panda(load_geometry=True)
state.robot_configuration.joint_values = [
    0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785, 0.02,
]
target_frame = robot_cell.robot_model.forward_kinematics(
    state.robot_configuration,
    robot_cell.get_end_effector_link_name(),
)
obstacle_frame = robot_cell.robot_model.forward_kinematics(
    state.robot_configuration,
    "panda_link4",
)
robot_cell.rigid_body_models["obstacle"] = RigidBody.from_mesh(Mesh.from_shape(Box(0.12)))
state.rigid_body_states["obstacle"] = RigidBodyState(obstacle_frame)

planner = PyRokiPlanner()
planner.set_robot_cell(robot_cell)

try:
    planner.check_collision(state, options={"full_report": True})
except CollisionCheckError as error:
    print("Starting collisions:", error.collision_pairs)

configuration = planner.inverse_kinematics(
    FrameTarget(target_frame, TargetMode.ROBOT),
    state,
    options={"max_iterations": 200},
)
state.robot_configuration = state.robot_configuration.merged(configuration)
planner.check_collision(state)  # no exception: the result is collision-free
```

PyRoKI currently produces one IK solution per starting configuration and does
not plan complete free-space or Cartesian trajectories. Reuse one planner and
merge every solution into the next state to benefit from its compiled-problem
cache. The complete example repeats the solve and prints both timings, making
the compilation cost and inexpensive warm solve visible.

### Cartesian and free-space motion planning

Beyond single IK poses, the capable backends plan whole motions. The two kinds:

- **Cartesian motion** follows a list of waypoints in linear space — the robot must pass through them, with little freedom in how. You build it from a `FrameWaypoints` (or `PointAxisWaypoints`) target and feed the previous IK result as the start state. The result is a trajectory you can deconstruct into cell states and visualize; the center points of its frames trace the path with no blending, straight interpolation between waypoints.
- **Free-space motion** plans from a start to a goal with the robot free to choose its path, constrained only by "do not collide." Over MoveIt this uses a randomized search by default (RRT-Connect), which means re-running the same request can yield a different trajectory each time. MoveIt exposes many parameters: planner algorithm, optimization objectives, that the defaults leave untouched.

A planning call returns a `JointTrajectory`. In Grasshopper you deconstruct it to get the sequence of cell states and step through them with a slider to animate the robot.

### Scaling up to ROS / MoveIt

The most capable option is MoveIt over a ROS bridge, and COMPAS FAB 2.0 adds full **ROS 2 / MoveIt 2** support alongside the legacy ROS 1 path. There are several ways to reach a MoveIt instance, in increasing order of self-setup:

1. **Someone else runs it.** If your robotics team already has MoveIt running, you just connect to its host: no Docker, nothing to install locally. Their ROS installation needs to run `rosbridge`, a fairly standard node that exposes ROS services over a WebSocket API.
2. **Run it locally without containers.** Conda-forge can install ROS directly on your machine. It is neither fast nor entirely trivial to set up, but once running it is a touch faster than Docker.
3. **Run it in Docker (the easy option).** COMPAS FAB provides ready-made Docker images packing entire ROS + MoveIt setups. You write (or copy) a `docker-compose` file that declares which nodes you want, then `docker compose up`. Pre-built compose files are linked from the docs (Backends → ROS).

The key API difference with MoveIt is direction: MoveIt owns the robot description, so you do not push a `RobotCell` to it: you *load the cell from MoveIt*. You add a `RosClient` component, connect it (it defaults to the local ROS), and pass it to the MoveIt planner. From there, FK, IK, and motion planning look the same as every other backend, just with the full network stack engaged, which is why MoveIt calls are a little slower than the in-process PyBullet equivalent: messages travel over WebSockets and back. Still responsive, just more layers.

### Adding a backend is not hard

Because the architecture splits each capability into small pieces, extending COMPAS FAB with a new backend is approachable. You create a small client class for the connection and small feature classes for each capability: for instance, support inverse kinematics by inheriting the IK base class and attaching it to your client. PyRoKI follows exactly this structure, with separate backend-feature files for setting the cell, setting its state, solving IK, and checking collisions. This is documented deliberately, because it is very useful, and contributions are explicitly welcome (including AI-assisted ones, see Chapter 8). Direct OMPL integration without ROS remains one possible future addition.

> **Cross-reference.** Each backend has its own quick-start page, and there is a dedicated "Choosing a backend" guide: https://compas.dev/compas_fab/latest/backends/. The backend architecture for extenders is at https://compas.dev/compas_fab/latest/developer/architecture/.

---

## Chapter 7 — From planning to execution

Planning produces a trajectory; running it on real hardware is a separate concern, and an intentionally setup-dependent one. The workshop kept this light because execution depends heavily on your robots, but pointed clearly at the tools that Gramazio Kohler Research uses.

### Modes of control

There are three broad approaches to driving a robot: **offline control** (generate the whole program, upload it, run it), **online non-real-time control**, and **online real-time control**. Traditional offline control means emitting vendor-specific code (RAPID for ABB, KRL for KUKA, VAL3 for Stäubli, URScript for UR) and uploading it to the controller. That works until it does not: the 3D concrete printing work at the NCCR DFAB needed to stream *hundreds of thousands* of frames, and uploading an offline program of that size simply crashed the controller. That problem is what drove our team toward online control and toward building our own tooling.

### COMPAS RRC — ABB robots

At the NCCR DFAB, `compas_rrc` is the execution layer for ABB robots, built originally for exactly the high-point-count streaming case above, where the ABB ROS drivers of the time were inadequate. It provides live communication with the controller and supports multi-tasking, multi-move, multi-controller, and multi-location setups. The "hello world" is small:

```python
import compas_rrc as rrc

abb = rrc.AbbClient(ros, "/rob1")
done = abb.send_and_wait(rrc.PrintText("Hello World"))
```

It offers a vocabulary of motions, signals, and custom instructions for real process control. In the full picture, the laptop runs COMPAS FAB and COMPAS RRC talking over `roslibpy` and a WebSocket bridge to a ROS core, which speaks to the RRC ROS driver, which speaks over TCP to the robot controller, with MoveIt available in the same stack for planning.

### UR-RTDE — Universal Robots

For Universal Robots, we use **UR-RTDE** (from SDU), which speaks the UR real-time data exchange interface. Same role as RRC, different vendor.

### Assembling multi-stage motions: `ActionChain`

A single planning call gives you one trajectory, but real workflows chain many together. A pick-and-place cycle is six or eight trajectories interleaved with *discrete* state changes: a gripper closes, a tool attaches, a rigid body becomes grasped. The backend-agnostic container that holds these together is the **`ActionChain`**.

A chain threads a single `RobotCellState` through an ordered list of `Action` objects. One `Action` class covers both kinds: an action *with* a trajectory is "planned" (the chain derives the post-state automatically from the last trajectory point); an action *without* a trajectory is a "state-change" action carrying an explicit `post_state` for discrete transitions.

```python
from compas_fab.robots import ActionChain

chain = ActionChain(name="pick_and_place", start_state=state, robot_cell=cell)
chain.append_trajectory("approach", approach_trajectory, tags=["approach"])
chain.append_trajectory("descend",  descend_trajectory,  tags=["linear"])
chain.append_state_change("grasp",  state_with_part_attached)
chain.append_trajectory("retract",  retract_trajectory,  tags=["retract"])

print(chain.duration)   # sum of trajectory durations
print(chain.end_state)  # post-state of the last action
```

Each action also carries `tags` (and a free-form attribute bag) so downstream execution can treat motions differently: approach vs. retract, linear vs. free. Chains serialize to JSON via the COMPAS data mechanism, and passing `robot_cell` at construction records a structural signature so a later `verify_cell()` raises a clear error if the cell has drifted. The repository's `10_kitchen_sink.ghx` is the end-to-end demonstration: FK, IK, Cartesian motion, and action chains under full ROS/MoveIt planning.

> **Cross-reference.** Action-chain design notes: https://compas.dev/compas_fab/latest/developer/action/. Runnable end-to-end pick-and-place examples (PyBullet and ROS) are linked from the Concepts page.

---

## Chapter 8 — Beyond a single robot: orchestration and AI assistance

Two closing topics that point past the workshop's core.

### Antikythera — orchestrating distributed fabrication

Once you can plan and execute for one robot, real construction projects need *coordination* across many actors: multiple robots, CNC machines, and humans, often in different locations and over long time horizons. [**Antikythera**](https://github.com/gramaziokohler/antikythera) is a protocol and runtime for exactly this: orchestrating distributed digital-fabrication processes across heterogeneous agents. You design your blueprints (processes) in a visual canvas, a bit like Grasshopper, but across machines.

It grew out of an internal research project (then called Graph Executor) used to execute the Semiramis project -a 23-metre structure of five planters in Zug, the Institute's first use of four robots in dynamic coordination- where the planning was done in partnership with Intrinsic (an Alphabet company) and execution ran on that early orchestration engine.

The core concepts:

- A **blueprint** is a graph of typed tasks: a DAG. Edges are dependencies; a task becomes `READY` when all the tasks it `depends_on` have `SUCCEEDED`. Inputs and outputs are typed *via COMPAS* (geometry, structured types, numbers, text — not raw JSON). **Composite tasks** hold an inner blueprint that the runtime expands on the fly, so a "pick and place" task can itself unfold into a full sub-blueprint, and can be **dynamically expanded** per element of your model — call it once per brick in a wall, in a configurable sequence, to drive an entire assembly.
- A **task** is one unit of work, just a block in the graph until an agent implements it.
- An **agent** is the code that actually performs a task. Agents have types (planning, execution, CNC control, even prompting a human to do something physical and report back), can be written in any language that complies with the message protocol (the team writes them in Python), and — crucially — can run *anywhere*: the CNC controller agent next to the actual CNC, the robot executor next to the robot control box, the planner in Grasshopper.

The task lifecycle is a five-state machine — `PENDING → READY → RUNNING → SUCCEEDED / FAILED` — with two execution modes: **exclusive** (one agent claims, one agent does it; the default for deterministic work) and **competitive** (many agents race, first to finish wins; useful for redundant or speculative compute). Coordination happens by messages: a new task is broadcast, agents claim it, the orchestrator allocates it, and the agent reports completion. Planned future work includes *reducers* — folding multiple results into one solution rather than only taking the first.

Antikythera is fully open source and containerized, so you can pull a `docker-compose` file and run it without manual setup. And it is not limited to robotic fabrication, it suits any workflow where distributed agents need to react to one another.

### LAMCP — AI-assisted Grasshopper

**LAMCP** ("Lambda MCP") is a small but useful tool, a Grasshopper bridge that lets an AI coding assistant inspect and edit a *live* Grasshopper session over the Model Context Protocol: read the canvas, wire components, set slider values, run RhinoCommon calls, hot-reload modules, all from inside the agent loop (usually Claude or Codex extensions in VS Code), without rebuilding userobjects or restarting Rhino.

It was built out of a very concrete frustration: hand-authoring and reviewing the Python inside Grasshopper components had become an impossible task to manage at scale. LAMCP itself is deliberately minimal — it just gives the LLM the ability to run Python inside the session and introspect everything; the intelligence lives on the model side. In practice the complexity it can handle is surprisingly high.

It has two halves: an MCP server (running in your system Python via `uvx lamcp`) and a bridge component (running inside Rhino), talking over loopback HTTP. To use it, install the `Lamcp_Bridge.ghuser` into Grasshopper's components folder and wire a `Boolean Toggle` set to `True` into its `enable` input, then register the server with your assistant — for Claude Code, `claude mcp add lamcp --scope user -- uvx lamcp`.

> **Cross-reference.** LAMCP: https://github.com/gramaziokohler/lamcp.

---

## Appendix — The example progression

The repository's `examples/` folder is a deliberate ramp: standalone Python first (run in VS Code), then Grasshopper definitions (open in Rhino 8). Each notes the backend it needs.

**Standalone Python**

| # | File | Shows | Backend |
|---|---|---|---|
| 01 | `01_hello_world.py` | Verify the install; print COMPAS and COMPAS FAB versions. | none |
| 02 | `02_robot_cell.py` | Load a UR5 cell from the library; inspect model, tools, joints, default state. | none |
| 03 | `03_forward_kinematics.py` | FK: joint values → `tool0` frame, closed-form. | Analytical |
| 04 | `04_inverse_kinematics.py` | IK: a target frame → all closed-form solutions. | Analytical |
| 05 | `05_collision_aware_ik.py` | Collision-aware IK avoiding a floor, verified with FK. | PyBullet |
| 05b | `05b_pyroki_collision_aware_ik.py` | Differentiable IK moves a redundant Panda posture out of collision while preserving its end-effector pose. | PyRoKI |

**Grasshopper**

| # | File | Shows | Backend |
|---|---|---|---|
| 00 | `00_install.ghx` | Installation check for Rhino/Grasshopper. | none |
| 06 | `06_visualize_and_pose.ghx` | Load a cell, set a configuration, visualize in Rhino. | none |
| 07 | `07_inverse_kinematics.ghx` | Analytical IK from a frame target, visualized. | Analytical |
| 08 | `08_build_robot_cell.ghx` | Build a cell from scratch: import a tool from a mesh, add a rigid body, attach the tool, solve IK. | Analytical |
| 09 | `09_plan_motion.ghx` | Plan a motion to a frame target over ROS/MoveIt; deconstruct the trajectory. | ROS / MoveIt |
| 10 | `10_kitchen_sink.ghx` | End-to-end: FK, IK, Cartesian motion, and action chains, full ROS/MoveIt. | ROS / MoveIt |
| 11 | `11_install_optionals.ghx` | Install the optional PyBullet backend for Rhino/Grasshopper. | none |

A natural learning path: run `01`–`05b` standalone to internalize the data model and kinematics, then move to Grasshopper `06`–`08` to see the same concepts interactively, and finally `09`–`10` once you have a MoveIt backend available.

---

*This companion was assembled from the workshop recording, the presentation slides, the workshop repository, and the official COMPAS FAB documentation. For anything that may have changed since the 2.0.1 launch, the documentation at https://compas.dev/compas_fab/latest/ is authoritative.*
