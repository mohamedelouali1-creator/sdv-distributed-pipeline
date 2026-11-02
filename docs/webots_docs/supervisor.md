# Supervisor

A **Supervisor** is a special type of `Robot` with additional powers. Any `Robot` can be turned into a supervisor when its `supervisor` field is set to `TRUE`.

A Supervisor can:

- modify the environment by adding or removing nodes to the scene;
- change node properties by modifying parameter values programmatically (e.g. move or set up a robot);
- start the creation of movies and animations;
- acquire measurements about the simulation state and track its evolution.

However, even a Supervisor cannot access the internal information and measurements of devices mounted on a **different** robot, such as camera images and distance sensor measurements.

> **Note:** In some special cases (closing a world and quitting its controllers, reloading the current world, opening a new world, or closing Webots) the Supervisor functions might return wrong values, and it might not be possible to retrieve fields and nodes. The return value will then be a `NULL` pointer or a default value. For functions returning a string, an empty string is returned instead of `NULL`.

## Index

- [Supervisor Functions (intro)](#supervisor-functions-intro)
- [Node retrieval](#node-retrieval)
- [Node info](#node-info)
- [Node type](#node-type)
- [`remove`](#remove)
- [`exportString`](#exportstring)
- [Field references from a node](#field-references-from-a-node)
- [Position / orientation / pose](#position--orientation--pose)
- [Center of mass](#center-of-mass)
- [Contact points](#contact-points)
- [Static balance](#static-balance)
- [Velocity](#velocity)
- [Save / load state, reset physics](#save--load-state-reset-physics)
- [`setJointPosition`](#setjointposition)
- [`restartController`](#restartcontroller)
- [`moveViewpoint`](#moveviewpoint)
- [`setVisibility`](#setvisibility)
- [Add force / torque](#add-force--torque)
- [`setLabel`](#setlabel)
- [`simulationQuit`](#simulationquit)
- [Simulation mode](#simulation-mode)
- [`simulationReset`](#simulationreset)
- [`simulationResetPhysics`](#simulationresetphysics)
- [World load / save / reload](#world-load--save--reload)
- [`exportImage`](#exportimage)
- [Movie recording](#movie-recording)
- [Animation recording](#animation-recording)
- [Field info](#field-info)
- [Get field value](#get-field-value)
- [Set field value](#set-field-value)
- [Insert / remove field values](#insert--remove-field-values)
- [Import a node from a string](#import-a-node-from-a-string)
- [Proto information](#proto-information)
- [Virtual reality headset](#virtual-reality-headset)
- [Contact Point](#contact-point)

---

## Supervisor Functions (intro)

As for a regular `Robot` controller, the `wb_robot_init`, `wb_robot_step`, etc. functions must be used in a Supervisor controller.

---

## Node retrieval

```python
from controller import Supervisor

class Supervisor(Robot):
    def getRoot(self): ...
    def getSelf(self): ...
    def getFromDef(self, name): ...
    def getFromId(self, id): ...
    def getFromDevice(self, device): ...
    def getSelected(self): ...
```

Get a handle to a node in the world.

- `getFromDef(name)` returns a handle to a node from its `DEF` name. The value can be used in subsequent calls requiring a `WbNodeRef`. If the node does not exist in the current world or is an internal node of a PROTO, it returns `NULL`. To retrieve an internal PROTO node, use `getFromProtoDef` instead.
  > **Note:** With procedural PROTO node regeneration, nodes retrieved by `getFromProtoDef` (and all descendant nodes/fields) may become invalid. After triggering regeneration, retrieve nodes/fields again using the Supervisor API.
  Dots (`.`) can be used as a scoping operator in the `DEF` parameter to search a node path in the hierarchy:
  ```c
  WbNodeRef node = wb_supervisor_node_get_from_def("ROBOT.JOINT.SOLID");
  ```
  This searches for a node named `SOLID` inside `JOINT`, inside `ROBOT`.
- `getFromId(id)` retrieves a handle from its unique identifier. Returns `NULL` if the identifier matches no node. Recommended only when the identifier is known beforehand (not for looping over all nodes). For example, W3D export XML nodes contain an `id` attribute matching this identifier.
- `getFromDevice(device)` retrieves the node handle for a `Device` object.
- `getRoot()` returns a handle to the root node — a `Group` node containing all top-level nodes visible in the scene tree. Like any `Group`, it has an `MFNode` field called `"children"` that can be parsed to read each node. See the `supervisor.wbt` sample world in `projects/samples/devices/worlds`.
- `getSelf()` returns a handle to the `Robot` node itself on which the controller runs. Utility that avoids defining a `DEF` name for it.
- `getSelected()` returns a handle to the currently selected node in the scene tree, or `NULL` if none is selected.

---

## Node info

```python
from controller import Node

class Node:
    def getId(self): ...
    def getDef(self): ...
    def getParentNode(self): ...
    def isProto(self): ...
    def getProto(self): ...
    def getFromProtoDef(self, name): ...
```

- `getDef()` retrieves the `DEF` name of the node. Returns the empty string if no `DEF` name is specified.
- `getId()` retrieves the unique identifier of the node.
- `getParentNode()` retrieves the direct parent node reference.
- `getProto()` returns the instance of the proto type corresponding to the node, or `NULL` if the node is not a PROTO node.
- `isProto()` returns `True` if the node is a PROTO node.
- `getFromProtoDef(name)` returns a handle to a node defined in the PROTO body of the specified node, from its `DEF` name. Works only for PROTO nodes.

---

## Node type

```python
from controller import Node

class Node:
    NO_NODE,
    # 3D rendering
    APPEARANCE, BACKGROUND, BILLBOARD, BOX, CAPSULE, COLOR, CONE, COORDINATE,
    CYLINDER, DIRECTIONAL_LIGHT, ELEVATION_GRID, FOG, GROUP, IMAGE_TEXTURE,
    INDEXED_FACE_SET, INDEXED_LINE_SET, MATERIAL, MESH, MUSCLE, NORMAL, PBR_APPEARANCE,
    PLANE, POINT_LIGHT, POINT_SET, POSE, SHAPE, SPHERE, SPOT_LIGHT, TEXTURE_COORDINATE,
    TEXTURE_TRANSFORM, TRANSFORM, VIEWPOINT,
    # robots
    ROBOT,
    # devices
    ACCELEROMETER, ALTIMETER, BRAKE, CAMERA, COMPASS, CONNECTOR, DISPLAY,
    DISTANCE_SENSOR, EMITTER, GPS, GYRO, INERTIAL_UNIT, LED, LIDAR,
    LIGHT_SENSOR, LINEAR_MOTOR, PEN, POSITION_SENSOR, PROPELLER,
    RADAR, RANGE_FINDER, RECEIVER, ROTATIONAL_MOTOR, SKIN, SPEAKER, TOUCH_SENSOR,
    VACUUM_GRIPPER,
    # misc
    BALL_JOINT, BALL_JOINT_PARAMETERS, CHARGER, CONTACT_PROPERTIES,
    DAMPING, FLUID, FOCUS, HINGE_JOINT, HINGE_JOINT_PARAMETERS, HINGE_2_JOINT,
    IMMERSION_PROPERTIES, JOINT_PARAMETERS, LENS, LENS_FLARE, PHYSICS, RECOGNITION,
    SLIDER_JOINT, SLOT, SOLID, SOLID_REFERENCE, TRACK, TRACK_WHEEL, WORLD_INFO, ZOOM

    def getType(self): ...
    def getTypeName(self): ...
    def getBaseTypeName(self): ...
```

- `getType()` returns a symbolic value corresponding to the node type. If the argument is `NULL`, it returns `WB_NODE_NO_NODE`. All node types are listed in `webots/nodes.h` (e.g. `WB_NODE_APPEARANCE`, `WB_NODE_LIGHT_SENSOR`).
- `getTypeName()` returns the node name as text. For a PROTO node, returns the PROTO name (e.g. `"E-puck"`, `"RectangleArena"`, `"Door"`). Otherwise it returns the same as `getBaseTypeName` (e.g. `"Robot"`, `"Appearance"`, `"LightSensor"`). Empty string if `NULL`.
- `getBaseTypeName()` returns the base type name (e.g. `"Robot"`, `"Appearance"`, `"LightSensor"`). Empty string if `NULL`.

> **Note [C++, Java, Python]:** In object-oriented APIs, the `WB_NODE_*` constants are available as static integers of the `Node` class (e.g. `Node::ROBOT`). They can be directly compared with the output of `Node::getType`.

---

## `remove`

```python
from controller import Node

class Node:
    def remove(self): ...
```

Removes the node from the Webots scene tree. If the node is the `Robot` node itself, it is removed only at the end of the step.

---

## `exportString`

```python
from controller import Node

class Node:
    def exportString(self): ...
```

Returns a string from which the node is constructed. In conjunction with `wb_supervisor_field_import_sf/mf_node_from_string`, it can be used to duplicate the node. An equivalent file can be produced in the Webots UI by selecting the node and using the Export button.

---

## Field references from a node

```python
from controller import Node

class Node:
    def getField(self, fieldName): ...
    def getFieldByIndex(self, index): ...
    def getNumberOfFields(self): ...
    def getBaseNodeField(self, fieldName): ...
    def getBaseNodeFieldByIndex(self, index): ...
    def getNumberOfBaseNodeFields(self): ...
```

- `getField(fieldName)` retrieves a handler to a node field in the scene tree, specified by its name. It can be a single field (`SF`) or a multiple field (`MF`). Returns `NULL` if no such field name exists for the node; otherwise a field handler.
  > **Note:** `getField` returns a valid handler even if the field is hidden.
- If a field is defined for the base (Webots) type of a node but does not appear in the scene tree because it is an internal field of a PROTO, use `getBaseNodeField(fieldName)` instead.
- Field handlers can also be retrieved by index with `getFieldByIndex(index)`. Valid indices are positive and lower than `getNumberOfFields()`. If arguments are invalid, `getFieldByIndex` returns `NULL` and `getNumberOfFields` returns `-1`. To retrieve an internal PROTO field, use `getBaseNodeFieldByIndex` and `getNumberOfBaseNodeFields` instead.
  > **Note:** Fields retrieved with `getBaseNodeField` / `getBaseNodeFieldByIndex` are **read-only**: they cannot be changed with `wb_supervisor_field_set_*`.

---

## Position / orientation / pose

```python
from controller import Node

class Node:
    def getPosition(self): ...
    def getOrientation(self): ...
    def getPose(self, fromNode=None): ...
    def enablePoseTracking(self, samplingPeriod, fromNode=None): ...
    def disablePoseTracking(self, fromNode=None): ...
```

Get the global (world) position/orientation of a node.

- `getPosition()` returns the position in the global (world) coordinate system. The node must be a `Pose` (or derived); otherwise a warning is printed and 3 `NaN` values are returned. Returns a vector of exactly 3 values.
- `getOrientation()` returns a matrix representing the rotation in the global coordinate system. The node must be a `Pose` (or derived); otherwise a warning is printed and 9 `NaN` values are returned. Returns 9 values interpreted as a 3×3 orthogonal rotation matrix:

  ```text
  [ R[0] R[1] R[2] ]
  [ R[3] R[4] R[5] ]
  [ R[6] R[7] R[8] ]
  ```

  Each column represents where each main axis (x, y, z) points in the node coordinate system. Columns (and rows) are pairwise orthogonal unit vectors (orthonormal basis). Because the matrix is orthogonal, its transpose is its inverse, so transposing gives the inverse rotation.

  To express a point's coordinates in the global system knowing its local coordinates:

  ```text
  p' = R * p + T
  ```

  where `p` is local, `R` is the rotation matrix from `getOrientation`, `T` is the position from `getPosition`, and `p'` is global.

- `getPose(fromNode=None)` returns 16 values as a 4×4 transformation matrix representing an absolute transform of the node. It returns the relative pose with respect to `fromNode`; if `fromNode` is `None`, it returns the absolute pose in the global coordinate system:

  ```text
  [ M[0]=R[0,0]  M[1]=R[0,1]  M[2]=R[0,2]   M[3]=T[0] ]
  [ M[4]=R[1,0]  M[5]=R[1,1]  M[6]=R[1,2]   M[7]=T[1] ]
  [ M[8]=R[2,0]  M[9]=R[2,1]  M[10]=R[2,2]  M[11]=T[2] ]
  [ M[12]=0      M[13]=0      M[14]=0       M[15]=1   ]
  ```

- `enablePoseTracking(samplingPeriod, fromNode=None)` forces Webots to stream poses to the controller, improving performance (the controller otherwise uses request-response). `samplingPeriod` determines how often pose data is sent. Both the node and `fromNode` must be `Pose` (or derived). If `fromNode` is `NULL` or invalid, it returns the absolute pose in the global coordinate system.
- `disablePoseTracking(fromNode=None)` disables pose data tracking. Both arguments should match those passed to `enablePoseTracking` to successfully disable tracking.

See `WEBOTS_HOME/projects/robots/neuronics/ipr/worlds/ipr_cube.wbt` for an example.

> **Note:** Returned pointers are valid during one time step only; memory is deallocated at the next step.

---

## Center of mass

```python
from controller import Node

class Node:
    def getCenterOfMass(self): ...
```

Returns the position of the center of mass of a `Solid` node (including descendant `Solid` nodes) in the global (world) coordinate system. The node must be a `Solid` (or derived); otherwise a warning is printed and 3 `NaN` values are returned. Returns a vector of exactly 3 values. If the node has a `NULL` physics node, the return value is always the zero vector.

See `WEBOTS_HOME/projects/samples/howto/center_of_mass/worlds/center_of_mass.wbt`.

> **Note:** The returned pointer is valid during one time step only; memory is deallocated at the next step.

---

## Contact points

```python
from controller import Node

class Node:
    def getContactPoints(self, includeDescendants=False): ...
    def enableContactPointsTracking(self, samplingPeriod, includeDescendants=False): ...
    def disableContactPointsTracking(self): ...
```

- `getContactPoints(includeDescendants=False)` returns a list of contact points of the given `Solid`. Points are in the global (world) coordinate system. The node must be a `Solid` (or derived) with no `Solid` parent. `includeDescendants` defines whether descendant nodes should also generate contact points. Returns the number of contact points in the list.
- `enableContactPointsTracking(samplingPeriod, includeDescendants=False)` forces Webots to stream contact points data to the controller, improving performance (the controller otherwise uses request-response). `samplingPeriod` determines how often data is sent.
- `disableContactPointsTracking()` disables contact points data tracking.

See `WEBOTS_HOME/projects/samples/howto/cylinder_stack/worlds/cylinder_stack.wbt`.

> **Note:** The returned pointer is valid during one time step only; memory is deallocated at the next step.

---

## Static balance

```python
from controller import Node

class Node:
    def getStaticBalance(self): ...
```

Returns the boolean value of the static balance test based on the support polygon of a solid. The node must be a `Solid` (or derived) with no `Solid` parent; otherwise a warning is printed and `False` is returned.

The support polygon is the convex hull of the solid's contact points projected onto a plane orthogonal to the gravity direction. The test checks whether the projection of the center of mass onto this plane lies inside or outside the support polygon.

---

## Velocity

```python
from controller import Node

class Node:
    def getVelocity(self): ...
    def setVelocity(self, velocity): ...
```

Get/set the angular and linear velocities of a `Solid` node.

- `getVelocity()` returns the absolute velocity (linear and angular) in the global (world) coordinate system. The node must be a `Solid` (or derived); otherwise a warning is printed and 6 `NaN` values are returned. Returns a vector of exactly 6 values: the first three are the linear velocities in x, y, z; the last three are the angular velocities around x, y, z.
- `setVelocity(velocity)` sets the absolute velocity (linear and angular) in the global coordinate system. The node must be a `Solid` (or derived); otherwise a warning is printed and nothing happens. `velocity` must contain exactly 6 values (same ordering as above).

---

## Save / load state, reset physics

```python
from controller import Node

class Node:
    def saveState(self, stateName): ...
    def loadState(self, stateName): ...
    def resetPhysics(self): ...
```

- `saveState(stateName)` saves the state of the node and all descendant nodes internally under the key `stateName`. The state can later be reverted with `loadState`. See the [Reset/Reload Matrix](#simulationreset).
- `loadState(stateName)` loads the state of the node and all descendants. `stateName` must be a valid value or the controller will fail. A valid value is a state saved with `loadState`, or the magic name `__init__`. The state at the beginning of the simulation is saved under `__init__`.
- `resetPhysics()` stops the inertia of the node and its descendants. If the node is physics-enabled (contains a `Physics` node), the linear and angular velocities of the corresponding body are reset to `0`, hence inertia is zeroed. Useful for resetting physics of a solid after changing its translation or rotation. To stop inertia of all solids, see `simulationResetPhysics`.

---

## `setJointPosition`

```python
from controller import Node

class Node:
    def setJointPosition(self, position, index=1): ...
```

Artificially sets the position of an active or passive joint. Particularly useful to programmatically set up the initial pose of a robot from a Supervisor, since the position changes immediately.

- `position` — new joint position.
- `index` — the axis to modify (valid indices per joint type below).

| Joint | Valid index value | Degrees of freedom |
|---|---|---|
| `SliderJoint` | 1 | 1 |
| `HingeJoint` | 1 | 1 |
| `Hinge2Joint` | 1 or 2 | 2 |
| `BallJoint` | 1, 2 or 3 | 3 |

---

## `restartController`

```python
from controller import Node

class Node:
    def restartController(self): ...
```

Restarts the controller of the given `Robot`. If a node other than a `Robot` is passed, no change is effected and a warning is printed. If the `Robot` has a robot window, it is restarted as well. If an extern controller is used, this only terminates the process; it does not start the controller again.

---

## `moveViewpoint`

```python
from controller import Node

class Node:
    def moveViewpoint(self): ...
```

Moves the `Viewpoint` to the given node. Equivalent to the *Move Viewpoint to Object* menu in the GUI.

---

## `setVisibility`

```python
from controller import Node

class Node:
    def setVisibility(self, from, visible): ...
```

Sets the visibility of a node from the specified `Camera`, `Lidar`, `RangeFinder` or `Viewpoint` node. It defines whether the node is visible in the image recorded by the `from` device.

- `from` — a `Camera`, `Lidar`, `RangeFinder` or `Viewpoint` node. In the case of a `Viewpoint`, the node is hidden/shown in the main 3D scene.
- `visible` — `False` to hide, `True` to show.

If the node has children, they are recursively hidden too. Any node type is allowed, but hiding a node with no visual appearance makes no sense. By default all nodes are visible; showing is relevant only for nodes previously hidden.

> **Note:** This function cannot hide `Fog` and `Background` nodes. Additionally, the visibility of `Propeller` helices may be overridden internally by Webots when running the simulation or selecting them from the scene tree.

---

## Add force / torque

```python
from controller import Node

class Node:
    def addForce(self, force, relative): ...
    def addForceWithOffset(self, force, offset, relative): ...
    def addTorque(self, torque, relative): ...
```

Add force or torque to a `Solid` node.

- `addForce(force, relative)` adds a force at the center of mass. `relative` defines whether the force is in the world coordinate system (`False`) or relative to the node (`True`).
- `addForceWithOffset(force, offset, relative)` adds a force at the location defined by `offset` (expressed in the node coordinate system).
- `addTorque(torque, relative)` adds a torque to the `Solid` node.

---

## `setLabel`

```python
from controller import Supervisor

class Supervisor(Robot):
    def setLabel(self, id, label, x, y, size, color, transparency=0, font='Arial'): ...
```

Overlays a text label on the 3D scene in Webots' main window.

- **`id`** — label identifier, in the range `0..65534`. Reuse the same value to change/update the label. Id `65535` is reserved for automatic video caption.
- **`label`** — text string containing only displayable characters in the range 32–127.
- **`x`, `y`** — coordinates of the upper-left corner of the text, relative to the upper-left corner of the 3D window, expressed as a fraction of the 3D window width/height (range 0–1).
- **`size`** — font size, expressed in the same unit as `y`.
- **`color`** — color as a 3-byte RGB integer; the most significant (leftmost hex) byte is red, the second green, the third blue.
- **`transparency`** — `0` = no transparency, `1` = fully transparent (invisible), intermediate = semi-transparent.
- **`font`** — the font used to draw the text. Standard fonts:

  `Arial`, `Arial Black`, `Comic Sans MS`, `Courier New`, `Georgia`, `Impact`, `Lucida Console`, `Lucida Sans Unicode`, `Palatino Linotype`, `Tahoma`, `Times New Roman`, `Trebuchet MS`, `Verdana`

**Examples:**

```c
wb_supervisor_set_label(0,"hello world",0,0,0.1,0xff0000,0,"Arial");
```

Displays "hello world" in red at the upper-left corner of the 3D window.

```c
wb_supervisor_set_label(1,"hello Webots",0,0.1,0.1,0x00ff00,0.5,"Impact");
```

Displays "hello Webots" in semi-transparent green, just below.

```c
supervisor_set_label(0,"hello universe",0,0,0.1,0xffff00,0,"Times New Roman");
```

Changes the "hello world" label into "hello universe", in yellow.

> **Note [MATLAB]:** In MATLAB, `color` must be a vector of the three RGB components `[RED GREEN BLUE]`, each between `0.0` and `1.0`. For example `[1 0 1]` represents magenta.

---

## `simulationQuit`

```python
from controller import Supervisor

class Supervisor(Robot):
    def simulationQuit(self, status): ...
```

Terminates the simulator and controller processes. Quits Webots as if using *File / Quit Webots*. As a result, all controller processes (including the calling supervisor) terminate.

It sends a request to quit and immediately returns to the controller process; it does not wait for effective termination. After calling it, the controller should call `wb_robot_cleanup` and then exit. The POSIX exit status returned by Webots is defined by `status` (e.g. `EXIT_SUCCESS` or `EXIT_FAILURE` from `stdlib.h`).

```c
#include <webots/robot.h>
#include <webots/supervisor.h>
#include <stdlib.h>

#define TIME_STEP 32

int main(int argc, char *argv[]) {
  wb_robot_init();
  ...
  while (! finished) {
    // your controller code here
    ...
    if (wb_robot_step(TIME_STEP) == -1)
      break;
  }
  saveExperimentsData();
  wb_supervisor_simulation_quit(EXIT_SUCCESS); // ask Webots to terminate
  wb_robot_cleanup(); // cleanup resources
  return 0;
}
```

In object-oriented languages there is no `wb_robot_cleanup`; the controller should call its destructor:

```cpp
#include <webots/Robot.hpp>
#include <webots/Supervisor.hpp>
#include <cstdlib>

#define TIME_STEP 32

using namespace webots;

int main(int argc, char *argv[]) {
  Supervisor *controller = new Supervisor();

  ...
  while (! finished) {
    // your controller code here
    ...
    if (controller->step(TIME_STEP) == -1)
      break;
  }
  controller->simulationQuit(EXIT_SUCCESS);  // ask Webots to terminate

  delete controller; // cleanup resources
  return 0;
}
```

---

## Simulation mode

```python
from controller import Supervisor

class Supervisor(Robot):
    SIMULATION_MODE_PAUSE, SIMULATION_MODE_REAL_TIME, SIMULATION_MODE_FAST

    def simulationGetMode(self): ...
    def simulationSetMode(self, mode): ...
```

- `simulationGetMode()` returns an integer matching the current simulation mode: paused, running in real time, or fast mode with/without graphical rendering. The value is updated during the previous call to `wb_robot_init` or `wb_robot_step`.
- `simulationSetMode(mode)` sets the simulation mode.
  > **Note:** If `WB_SUPERVISOR_SIMULATION_MODE_PAUSE` is set by the current supervisor, calling `wb_robot_step(time_step)` with a non-zero `time_step` makes the controller wait until the simulation is resumed. `wb_robot_step(0)` can be useful to send information to Webots while paused (modifying, moving, adding or deleting objects). The simulation can then continue with e.g. `wb_supervisor_simulation_set_mode(WB_SUPERVISOR_SIMULATION_MODE_FAST)`.

The current mode can also be changed by the user via the corresponding buttons in the UI.

| Mode | Description |
|---|---|
| `WB_SUPERVISOR_SIMULATION_MODE_PAUSE` | The simulation is paused. |
| `WB_SUPERVISOR_SIMULATION_MODE_REAL_TIME` | The simulation runs as close as possible to real time. |
| `WB_SUPERVISOR_SIMULATION_MODE_FAST` | The simulation runs as fast as possible without graphical rendering. |

---

## `simulationReset`

```python
from controller import Supervisor

class Supervisor(Robot):
    def simulationReset(self): ...
```

Sends a request to the simulator process to reset the simulation at the end of the step. Details are in the User Guide; the only difference is that the supervisor and robot controllers are **not** restarted. If needed, restart them with `restartController`. You may wish to save data to a file to reload it when they restart.

### Reset/Reload Matrix

Definitions:

- **Reload** — the reload button in the UI and `wb_supervisor_world_reload`.
- **Reset from user interface** — the reset button in the UI.
- **Reset from Supervisor** — `wb_supervisor_simulation_reset`.
- **Load node's state from Supervisor** — `wb_supervisor_node_save/load_state`.
- **Reset physics** — `wb_supervisor_simulation_reset_physics`.
- **Reset node's physics** — `wb_supervisor_node_reset_physics`.

| Element | Reload | Reset from UI | Reset from Supervisor | Load node's state | Reset physics | Reset node's physics |
|---|---|---|---|---|---|---|
| Resets simulation time | Yes | No | | | | |
| Removes nodes | Yes | No | | | | |
| Restarts controller | Yes | No | | | | |
| Stops sounds | Yes | No | | | | |
| Resets random seeds | Yes | No | | | | |
| Resets physics | Yes | Yes (scoped) | Yes | Yes (scoped) | | |
| Resets physics plugin | Yes | No | | | | |
| Resets all fields | Yes | No | | | | |
| Adds removed nodes | Yes | No | | | | |

Per-device reset behavior:

| Device | Reset from UI | Reset from Supervisor | Load node's state | Reset node's physics |
|---|---|---|---|---|
| `Brake` | Resets | Releases | N/A | |
| `Charger` | Resets | Resets the `battery` field and the `emissiveColor` field of the `Material` node of the first `Shape` child | Loads the `battery` field and resets the `emissiveColor` field of the `Material` node of the first `Shape` child | N/A |
| `Connector` | Resets | Resets the `isLocked` field | N/A | N/A |
| `Display` | Resets | Clears | N/A | |
| `Emitter`/`Receiver` | Resets | Clears the message queue | N/A | |
| `Joint`/`Motor` | Resets | Resets position, velocity, acceleration, available torque and available force | Loads position; resets velocity, acceleration, available torque and available force | N/A |
| `LED` | Resets | If first child is a `Light`, resets its `color` field and switches the LED off; if first child is a `Shape`, resets the `emissiveColor` field of its `Material` node | N/A | |
| `Lidar` | Resets | Resets the position of the rotating head | N/A | |
| `Pen` | Resets | Cleans the painted textures | N/A | |
| `Propeller` | Resets | Resets the slow helix and its initial position | N/A | |
| `Robot` | Resets | Resets the `battery` field, removes all supervisor labels, resets node visibility and restarts the controller | Loads the `battery` field, removes all supervisor labels, resets node visibility | N/A |
| `Solid` | Resets | Resets `translation` and `rotation` fields and physics | Loads `translation` and `rotation` fields and resets physics | N/A |
| `Track` | Resets | Resets the motor position and the `translation` field of the `textureTransform` node of the `Appearance` node of the first `Shape` child | Loads the motor position and the `translation` field of the `textureTransform` node of the `Appearance` node of the first `Shape` child | N/A |
| `Viewpoint` | Resets | Resets `orientation`, `position`, `near`, `far` and `fieldOfView` | Loads `orientation`, `position`, `near`, `far` and `fieldOfView` | N/A |

---

## `simulationResetPhysics`

```python
from controller import Supervisor

class Supervisor(Robot):
    def simulationResetPhysics(self): ...
```

Sends a request to the simulator to stop the movement of all physics-enabled solids in the world and reset the random number generator. For any `Solid` containing a `Physics` node, the linear and angular velocities are reset to `0`, zeroing inertia. Implemented by calling ODE's `dBodySetLinearVel` and `dBodySetAngularVel` with a zero velocity for all bodies. Especially useful for resetting a robot to its initial position and inertia. To stop the inertia of a single `Solid`, see `Node.resetPhysics`.

---

## World load / save / reload

```python
from controller import Supervisor

class Supervisor(Robot):
    def worldLoad(self, file): ...
    def worldSave(self, file=None): ...
    def worldReload(self): ...
```

- `worldLoad(file)` asks the simulator to stop the current simulation and immediately load the given world. All supervisor and robot controller processes are terminated, and new ones are restarted with the new world. You may wish to save data to a file to reload it from the new world.
- `worldSave(file=None)` saves the current world. `file` is the target path; it should end with `.wbt`, and can be absolute or relative to the current supervisor controller. If `None`, the current world path is used (simple save). Returns a boolean indicating success. **Warning:** it can silently overwrite existing files.
  > **Note [C++, Java, Python, MATLAB]:** Only the C API requires passing `NULL` for a simple save. For the others, `Robot.worldSave` can be called without argument.
- `worldReload()` asks the simulator to immediately reload the current world. All supervisor and robot controller processes are terminated and restarted. You may wish to save data to a file to reload it when they restart.

---

## `exportImage`

```python
from controller import Supervisor

class Supervisor(Robot):
    def exportImage(self, file, quality): ...
```

Saves the current image of Webots' main window into a JPEG file, suitable for building a webcam system. If the target file exists, it is silently overwritten.

- `file` — valid (absolute or relative) file name, e.g. `"snapshot.jpg"` or `"/var/www/html/images/snapshot.jpg"`. A temporary file is saved first, then renamed to the requested name, avoiding an unfinished (corrupted) file for webcam applications.
- `quality` — JPEG quality in the range `1..100`.

---

## Movie recording

```python
from controller import Supervisor

class Supervisor(Robot):
    def movieStartRecording(self, file, width, height, codec, quality, acceleration, caption): ...
    def movieStopRecording(self): ...
    def movieIsReady(self): ...
    def movieFailed(self): ...
```

Export the current simulation into a movie file.

- `movieStartRecording(...)` starts saving the current simulation into a movie. Creation completes after `movieStopRecording`. The movie is saved in `file`; if it does not end with `.mp4`, the extension is added automatically. If the target exists, it is silently overwritten.
  - `codec` — the codec; currently only MPEG-4/AVC is available and the value is ignored.
  - `quality` — compression factor affecting quality and file size, `1..100`. Too small a value may cause the encoder to fail (bitrate too low).
  - The frame rate is automatically computed from `basicTimeStep` to produce a real-time movie.
  - `acceleration` — acceleration factor relative to real simulation time (default `1`, i.e. no acceleration).
  - `caption` — if `True`, a default caption is printed in the top-right corner showing the current acceleration value.
- `movieIsReady()` returns `True` if the application is ready to start recording (no other recording process running). Can be used to check whether encoding is complete and the file created. Note: if recording failed, this still returns `True`; use `movieFailed()` to detect failure.
- `movieFailed()` returns `True` if the recording process failed. Reset to `False` after starting a new recording.

---

## Animation recording

```python
from controller import Supervisor

class Supervisor(Robot):
    def animationStartRecording(self, file): ...
    def animationStopRecording(self): ...
```

Export the current simulation into an animation file.

- `animationStartRecording(file)` starts saving the current simulation into an animation. Creation completes after `animationStopRecording`. Only one animation can be created at a time. Saved in `file`; if the target exists, it is silently overwritten. The filename should end with `.html`. The frame rate is automatically computed from `basicTimeStep` for a real-time animation.
- Both starting and stopping return a boolean indicating success.

---

## Field info

```python
from controller import Field

class Field:
    SF_BOOL, SF_INT32, SF_FLOAT, SF_VEC2F, SF_VEC3F, SF_ROTATION, SF_COLOR, SF_STRING,
    SF_NODE, MF, MF_BOOL, MF_INT32, MF_FLOAT, MF_VEC2F, MF_VEC3F, MF_ROTATION, MF_COLOR,
    MF_STRING, MF_NODE

    def getName(self): ...
    def getType(self): ...
    def getTypeName(self): ...
    def getCount(self): ...
    def getActualField(self): ...
    def enableSFTracking(self, samplingPeriod): ...
    def disableSFTracking(self): ...
```

- `getName()` returns the field name. Empty string if `NULL`.
- `getType()` returns the field data type as a symbolic value. `NULL` → `0`. Field types are defined in `webots/supervisor.h` (e.g. `WB_SF_FLOAT`, `WB_MF_NODE`, `WB_SF_STRING`). `WB_MF` is a bit mask that can be used to check whether a type is a single field (SF) or a multiple field (MF).
- `getTypeName()` returns the data type as text. Field type names are defined in the VRML97 specifications (e.g. `"SFFloat"`, `"MFNode"`, `"SFString"`). Empty string if `NULL`.
- `getCount()` returns the number of items of a multiple field (MF). If an SF or `NULL` is passed, returns `-1`. Hence it can be used to test whether a field is MF or SF.
- `getActualField()` returns the field in the scene tree associated with the given field, allowing you to retrieve a modifiable field reference from an internal field reference (e.g. returned by `getBaseNodeField` or `wb_supervisor_proto_get_field`). If the argument is invalid or has no associated tree field, returns `NULL`. If not `NULL`, the returned field is guaranteed to be modifiable.
- `enableSFTracking(samplingPeriod)` forces Webots to stream field data to the controller, improving performance (the controller otherwise uses request-response). `samplingPeriod` determines how often the data is sent. Limited to single fields.
- `disableSFTracking()` disables field data tracking. Limited to single fields.

> **Note [C++, Java, Python]:** In object-oriented APIs, the `SF_*` and `MF_*` constants are available as static integers of the `Field` class (e.g. `Field::SF_BOOL`). They can be directly compared with the output of `Field::getType`.

---

## Get field value

```python
from controller import Field

class Field:
    def getSFBool(self): ...
    def getSFInt32(self): ...
    def getSFFloat(self): ...
    def getSFVec2f(self): ...
    def getSFVec3f(self): ...
    def getSFRotation(self): ...
    def getSFColor(self): ...
    def getSFString(self): ...
    def getSFNode(self): ...
    def getMFBool(self, index): ...
    def getMFInt32(self, index): ...
    def getMFFloat(self, index): ...
    def getMFVec2f(self, index): ...
    def getMFVec3f(self, index): ...
    def getMFRotation(self, index): ...
    def getMFColor(self, index): ...
    def getMFString(self, index): ...
    def getMFNode(self, index): ...
```

- `get_sf_*` functions retrieve the value of a single field (SF). The field type must match the function name, otherwise the return value is undefined (and a warning is printed). If the field is `NULL`, has the wrong type, or the index is invalid, a default value is returned: `0` / `0.0` for integers/doubles, `false` for booleans, `NULL` for vectors and pointers, `""` for strings.
- `get_mf_*` functions work the same way but for multiple fields (MF). They take an additional `index` referring to the item index. The type must match. `index` should be between `-total_items` and `total_items - 1`; a negative index counts from the last element. Index `-1` is the last item; index `0` (or `-total_items`) is the first.

> **Note:** If a `set_*` function is executed just before a corresponding `get_*` function in the same time step, the controller library does not query Webots but answers directly with the value just set.

---

## Set field value

```python
from controller import Field

class Field:
    def setSFBool(self, value): ...
    def setSFInt32(self, value): ...
    def setSFFloat(self, value): ...
    def setSFVec2f(self, values): ...
    def setSFVec3f(self, values): ...
    def setSFRotation(self, values): ...
    def setSFColor(self, values): ...
    def setSFString(self, value): ...
    def setMFBool(self, index, value): ...
    def setMFInt32(self, index, value): ...
    def setMFFloat(self, index, value): ...
    def setMFVec2f(self, index, values): ...
    def setMFVec3f(self, index, values): ...
    def setMFRotation(self, index, values): ...
    def setMFColor(self, index, values): ...
    def setMFString(self, index, value): ...
```

- `set_sf_*` functions assign a value to a single field (SF). The field type must match the function name, otherwise the value remains unchanged (and a warning is printed).
- `set_mf_*` functions work the same way but for a multiple field (MF). They take an additional `index`. The type must match. `index` should be between `-total_items` and `total_items - 1`; a negative index counts from the last element. Index `-1` is the last item; index `0` (or `-total_items`) is the first.

**Ordering of set operations:** Set operations are received by Webots from possibly several supervisors running concurrently. For reproducible results, they are executed only once all set operations are received, just before advancing simulation time. The execution order is defined by the order of `Robot` nodes in the scene tree.

As a consequence, if a supervisor sets a node's `translation` and immediately retrieves its absolute position with `wb_supervisor_node_get_position`, it will get the previous position. To retrieve the new position, call `wb_robot_step` with a non-zero argument before getting the position.

An exception applies if one of the following functions is executed — in that case, the set operations queued in the current step of this controller are executed just before the insert, import or remove operation:

- `wb_supervisor_field_insert_mf_*`
- `wb_supervisor_field_import_mf_node_from_string`
- `wb_supervisor_field_import_sf_node_from_string`
- `wb_supervisor_field_remove_mf`
- `wb_supervisor_field_remove_sf`

> **Note:** Since Webots 7.4.4, the inertia of a solid is no longer automatically reset when changing its `translation` or `rotation` with `set_sf_vec2f` / `set_sf_rotation`. If needed, explicitly call `resetPhysics`.

**Examples:** `texture_change.wbt` in `projects/samples/howto/texture_change/worlds` shows how to change a texture from a supervisor while running. `soccer.wbt` in `projects/samples/demos/worlds` shows getting and setting fields.

---

## Insert / remove field values

```python
from controller import Field

class Field:
    def insertMFBool(self, index, value): ...
    def insertMFInt32(self, index, value): ...
    def insertMFFloat(self, index, value): ...
    def insertMFVec2f(self, index, values): ...
    def insertMFVec3f(self, index, values): ...
    def insertMFRotation(self, index, values): ...
    def insertMFColor(self, index, values): ...
    def insertMFString(self, index, value): ...
    def removeMF(self, index): ...
    def removeSF(self): ...
```

- `insert_mf_*` functions insert an item into a multiple field (MF). The field type must match the function name, otherwise the field remains unchanged (and a warning is printed). `index` defines the insertion position and can be positive or negative:
  - `0`: insert at the beginning.
  - `1`: insert at the second index.
  - `2`: insert at the third index.
  - `-1`: insert at the last index.
  - `-2`: insert at the second index from the end.
  - `-3`: insert at the third index from the end.
- `remove_sf` / `remove_mf` remove an item from a specified field (SF or MF). If the item is the `Robot` node itself, it is removed only at the end of the step.

---

## Import a node from a string

```python
from controller import Field

class Field:
    def importMFNodeFromString(self, position, nodeString): ...
    def importSFNodeFromString(self, nodeString): ...
```

Import a Webots node into an `MF_NODE` or `SF_NODE` field (typically a `"children"` field). The node is defined in `node_string`.

> **Note:** Only PROTOs previously declared as IMPORTABLE EXTERNPROTO can be spawned using the Supervisor. This can be done by pressing the similarly named button above the scene tree.

`position` defines the insertion position in the `MF_NODE` and can be positive or negative:

- `0`: insert at the beginning of the scene tree.
- `1`: insert at the second position.
- `2`: insert at the third position.
- `-1`: insert at the last position.
- `-2`: insert at the second position from the end.
- `-3`: insert at the third position from the end.

Typically used to add a node into a `"children"` field. A node can be imported into the scene tree by calling this with the `"children"` field of the root node.

Example — create a new robot with a specific controller:

```python
from controller import Supervisor

supervisor = Supervisor()

rootNode = supervisor.getRoot()  # get root of the scene tree
rootChildrenField = rootNode.getField('children')
rootChildrenField.importMFNodeFromString(4, 'DEF MY_ROBOT Robot { controller "my_controller" }')

...
```

> **Note:** To remove a node, use `wb_supervisor_field_remove_mf`.

---

## Proto information

```python
from controller import Proto

class Proto:
    def getTypeName(self): ...
    def isDerived(self): ...
    def getParent(self): ...
```

- `getTypeName()` returns the type name of a proto instance as defined in the PROTO file. Empty string if `NULL`.
- `isDerived()` returns `True` if the proto instance is derived from another proto type.
- `getParent()` returns the instance of the parent proto type corresponding to the given proto instance.

### Proto fields

```python
from controller import Proto

class Proto:
    def getField(self, fieldName): ...
    def getFieldByIndex(self, index): ...
    def getNumberOfFields(self): ...
```

- `getField(fieldName)` returns the field of a proto instance corresponding to the given field name. Returns `NULL` if the field does not exist or the proto is invalid.
- `getFieldByIndex(index)` returns the field corresponding to the given index. Returns `NULL` if the field does not exist or the proto is invalid.
- `getNumberOfFields()` returns the number of fields of a proto instance. Returns `-1` if the proto is invalid.

---

## Virtual reality headset

```python
from controller import Supervisor

class Supervisor(Robot):
    def virtualRealityHeadsetIsUsed(self): ...
    def virtualRealityHeadsetGetPosition(self): ...
    def virtualRealityHeadsetGetOrientation(self): ...
```

- `virtualRealityHeadsetIsUsed()` returns `True` if a VR headset is currently used to view the simulation. See the User Guide for more information on using a VR headset.
- `virtualRealityHeadsetGetPosition()` and `virtualRealityHeadsetGetOrientation()` return respectively the current position (vector of 3 doubles) and orientation (matrix of 9 doubles, a 3×3 orthogonal rotation matrix) of the VR headset:

  ```text
  [ R[0] R[1] R[2] ]
  [ R[3] R[4] R[5] ]
  [ R[6] R[7] R[8] ]
  ```

If the position/orientation is not tracked or no VR headset is used, these functions return `NaN` values.

---

## Contact Point

A contact point object is defined by the following structure:

```python
from controller import ContactPoint

ContactPoint:
    def __init__(self):
        self.point -> list[float]
        self.node_id -> int
    def getPoint(self): ...
    def getNodeId(self): ...
```

- `point` — position of a contact point expressed in the global (world) coordinate system.
- `node_id` — ID of the node associated with the contact point.
