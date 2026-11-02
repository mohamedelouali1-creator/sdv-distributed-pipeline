# Motor

> Derived from **Device**.

```vrml
Motor {
  SFFloat  acceleration      -1       # {-1, [0, inf)}
  SFFloat  consumptionFactor 10       # [0, inf)
  SFVec3f  controlPID        10 0 0   # any positive vector
  SFFloat  minPosition       0        # (-inf, inf)
  SFFloat  maxPosition       0        # (-inf, inf)
  SFFloat  maxVelocity       10       # [0, inf)
  SFFloat  multiplier        1        # (inf, 0[ or ]0, inf)
  SFString sound             ""       # any string
  MFNode   muscles           []       # {Muscle, PROTO}
}
```

## Index

- [Description](#description)
- [Field Summary](#field-summary)
- [Units](#units)
- [Initial Transformation and Position](#initial-transformation-and-position)
- [Position Control](#position-control)
- [Velocity Control](#velocity-control)
- [Force and Torque Control](#force-and-torque-control)
- [Motor Limits](#motor-limits)
- [Coupled Motors](#coupled-motors)
- [Naming Convention](#naming-convention)
- [Coupled Motor Limits](#coupled-motor-limits)
- [Energy Consumption](#energy-consumption)
- [Kinematics Mode](#kinematics-mode)
- [Motor Functions](#motor-functions)

---

## Description

A `Motor` node is an **abstract** node (not instantiated); its derived classes are `RotationalMotor` and `LinearMotor`. They can be used in a mechanical simulation to power a joint, producing motion along or around one of its axes.

- A `RotationalMotor` can power a `HingeJoint` (or `Hinge2Joint`) when placed inside the `device` field (or `device` / `device2`) of those nodes. It produces a rotational motion around the chosen axis.
- A `LinearMotor` can power a `SliderJoint`, producing a sliding motion along its axis.

---

## Field Summary

- **`acceleration`** — default acceleration of the P-controller, in `[m/s²]` for linear motors and `[rad/s²]` for rotational motors. `-1` (infinite) means acceleration is not limited by the P-controller. Can be changed at runtime with `wb_motor_set_acceleration`.
- **`consumptionFactor`** — how much energy is consumed by the motor if battery simulation is enabled in the ancestor `Robot` node. See [Energy Consumption](#energy-consumption).
- **`controlPID`** — initial `P`, `I`, `D` gains of the motor PID controller:
  - **P** (proportional) — high P gives a large response to a small error (more sensitive, possibly unstable); small P needs more steps but is more stable.
  - **I** (integral) — accelerates motion toward the target and eliminates steady-state error; can overshoot.
  - **D** (derivative) — predicts system behavior, improves settling time and stability.
  - The gains can be changed at runtime with `wb_motor_set_control_pid`.
- **`minPosition` / `maxPosition`** — soft limits for the target position, in `[m]` for `LinearMotor` and `[rad]` for `RotationalMotor`. See [Motor Limits](#motor-limits).
- **`maxVelocity`** — upper limit and default value for motor velocity, in `[m/s]` (linear) or `[rad/s]` (rotational). Can be changed with `wb_motor_set_velocity`. Must be positive (default `10`).
- **`multiplier`** — factor by which position, velocity and force/torque commands sent by the controller are multiplied. Only `wb_motor_set_position`, `wb_motor_set_velocity`, `wb_motor_set_torque` and `wb_motor_set_force` are affected. Default `1`.
  > **Note:** With `multiplier != 1`, the values of `minPosition`, `maxPosition` and `maxVelocity` shown in the interface do **not** reflect the practical limits. For example, with `multiplier = 2` and `maxVelocity = 10`, the maximal velocity the controller can set is `5`, not `10`.
- **`sound`** — URL of a WAVE sound file. If it starts with `http://` or `https://`, Webots fetches it from the web; otherwise it is relative to the world or PROTO file location. The sound is modulated in volume and pitch according to the motor velocity.
- **`muscles`** — optional `Muscle` nodes that graphically display the contraction of an artificial muscle connecting the parent `Solid` and the `Joint` endPoint. Not available for the `Track` node.

---

## Units

The position of a motor corresponds to joint position as defined in `JointParameters`. A rotational motor uses `[rad]`, a linear motor uses `[m]`.

| Quantity | Rotational | Linear |
|----------|------------|--------|
| Position | rad (radian) | m (meter) |
| Velocity | rad/s (radian per second) | m/s (meter per second) |
| Acceleration | rad/s² (radian per second squared) | m/s² (meter per second squared) |

---

## Initial Transformation and Position

`minPosition` and `maxPosition` are defined with respect to the joint's zero position (see `position` in `JointParameters`).

---

## Position Control

The standard way to operate a motor is direct **position control**. The user specifies a target position with `wb_motor_set_position`; the P-controller then takes the desired velocity, acceleration and motor force into account to move the motor to the target position.

Position control is carried out in three stages:

1. **Robot controller (user code)** — decides which position, velocity, acceleration and motor force to use.
2. **Motor P-controller (Webots)** — computes the current motor velocity `Vc`.
3. **Physics simulator (ODE joint motors)** — applies the motion.

At each simulation step, the PID controller recomputes `Vc`:

```c
error = Pt - Pc;
error_integral += error * ts;
error_derivative = (previous_error - error) / ts;
Vc = P * error + D * error_derivative + I * error_integral;
if (abs(Vc) > Vd)
  Vc = sign(Vc) * Vd;
if (A != -1) {
  a = (Vc - Vp) / ts;
  if (abs(a) > A)
    a = sign(a) * A;
  Vc = Vp + a * ts;
}
```

where:

- `Vc` — current motor velocity (`rad/s` or `m/s`)
- `P`, `I`, `D` — PID gains from `controlPID` or `wb_motor_set_control_pid`
- `Pt` — target position (`wb_motor_set_position`)
- `Pc` — current motor position
- `Vd` — desired velocity from `maxVelocity` (default) or `wb_motor_set_velocity`
- `a` — acceleration required to reach `Vc` in one time step
- `Vp` — motor velocity of the previous time step
- `ts` — simulation time step duration (`basicTimeStep` of `WorldInfo`, in seconds)
- `A` — acceleration from the `acceleration` field (default) or `wb_motor_set_acceleration`

> **Note:** `error_integral` and `previous_error` are both reset to `0` after every call to `wb_motor_set_control_pid`.

---

## Velocity Control

Motors can also be used with **velocity control** instead of position control. This requires two function calls:

1. Call `wb_motor_set_position` with `INFINITY` as the position.
2. Specify the desired velocity (positive or negative) with `wb_motor_set_velocity`.

This initiates continuous motor motion at the desired speed, taking the specified acceleration and motor force into account:

```c
wb_motor_set_position(motor, INFINITY);
wb_motor_set_velocity(motor, 6.28);  // 1 rotation per second
```

`INFINITY` is a C macro corresponding to the IEEE 754 floating-point standard (C99/C++). In Java use `Double.POSITIVE_INFINITY`; in Python use `float('inf')`; in MATLAB use `inf`.

---

## Force and Torque Control

As an alternative to the PID controller, Webots allows directly specifying the force (resp. torque) applied by a motor, using `wb_motor_set_force` (resp. `wb_motor_set_torque`). This switches off the PID controller. A subsequent call to `wb_motor_set_position` restores position control.

**Care:** The force/torque is applied continuously, so the motor will accelerate indefinitely (and eventually explode) unless a functional force/torque control algorithm is used.

### Motor Control Summary

| | position control | velocity control | force or torque control |
|---|---|---|---|
| uses PID-controller | yes (PID applied on velocity) | no (internal ODE control loop on force/torque) | no |
| `wb_motor_set_position()` | *specifies the desired position* | should be set to `INFINITY` | switches to position/velocity control |
| `wb_motor_set_velocity()` | specifies the max velocity | *specifies the desired velocity* | ignored |
| `wb_motor_set_acceleration()` | specifies the max acceleration | specifies the max acceleration | ignored |
| `wb_motor_set_available_force()` / `..._torque()` | specifies the available force/torque | specifies the available force/torque | specifies the max force/torque |
| `wb_motor_set_force()` / `..._torque()` | switches to force/torque control | switches to force/torque control | *specifies the desired force/torque* |

---

## Motor Limits

`minPosition` and `maxPosition` define the **soft limits** of the motor. Motor zero position and joint zero position coincide (see `position` in `JointParameters`). Soft limits specify software boundaries beyond which the PID controller will not attempt to move: if the target exceeds them, it is clipped into range.

- `minPosition` must always be `<=` motor position and `maxPosition` must be `>=` motor position.
- When both are `0` (default), soft limits are deactivated.
- Soft limits can be overstepped if an external force exceeding the motor force is applied (e.g. the weight of a robot).

When both soft and hard limits (`minStop`, `maxStop`, see `JointParameters`) are active, the soft range must be inside the hard range: `minStop <= minPosition` and `maxStop >= maxPosition`. Simulation instability can appear if the position equals a hard limit at startup. Warnings are displayed if these rules are not respected.

---

## Coupled Motors

If multiple motors (`RotationalMotor`, `LinearMotor` or a mix) share the same **name structure** and belong to the same `Robot`, they are considered **coupled**. When sending a command to one (e.g. `wb_motor_set_position` or `wb_motor_set_velocity`), the same instruction is relayed to all siblings. What each motor actually enforces depends on its own `multiplier`.

> **Note:** Motors are logically coupled, not mechanically. If one is physically blocked, the others are unaffected. This is useful in force-control mode to simulate a mechanical differential: apply the same torque to multiple coupled motors and the physics engine adapts the speeds accordingly (works for regular cars and 4x4 vehicles with 3 differentials). `multiplier` is also useful (e.g. a central differential splitting 40%–60%). This parameter does not depend on speed; it is a mechanical setting.

> **Note:** Commands should be given to only one of the coupled motors at a time to avoid conflicts. It is not possible to use position control on one motor and velocity control on another at the same time: whatever command is given is relayed to all siblings, overwriting prior settings. Only the last command is enforced across the coupling.

---

## Naming Convention

Coupled motors are named `"motor name::specifier name"`, with `::` as delimiter:

- Before `::` — the coupling group; all devices sharing this string are coupled.
- After `::` — uniquely identifies each motor among its siblings.

When requesting the tag with `wb_robot_get_device`, the full name (including the specifier) must be provided; otherwise no match is found and `NULL` is returned.

---

## Coupled Motor Limits

Since each motor applies the received command according to its own `multiplier`, position and velocity limits must be consistent across coupled motors. In a coupled context, these limits must be exactly a factor of each other.

> **Note:** This rule is enforced only for `minPosition`, `maxPosition` and `maxVelocity`. For `maxForce` and `maxTorque` it is not: if a command beyond the limit is demanded due to the multiplier, warning messages are silenced but the limit specified in the motor fields is still respected.

Example: four coupled motors with multipliers `2`, `0.5`, `4` and `-4`:

| | A (2) | B (0.5) | C (4) | D (-4) |
|---|---|---|---|---|
| `minPosition` | -1 | -0.25 | -2 | -4 |
| `maxPosition` | 2 | 0.5 | 4 | 2 |
| `maxVelocity` | 10 | 2.5 | 20 | 20 |

> **Note:** For negative multipliers, use the absolute value of the limit. `minPosition` and `maxPosition` are exceptions: with negative multipliers the two values may need to be swapped (as for motor D above).

> **Note:** If one motor of a coupling set has unlimited position (`minPosition = maxPosition = 0`), all its siblings must be unlimited too. This constraint is not enforced for acceleration.

---

## Energy Consumption

If the ancestor `Robot` of a `Motor` has a `battery` field defined, energy consumption is computed for the whole robot, summing the consumption of every device including this motor. Energy (in Joules) is the integral of power (in Watts) over time.

For a rotational motor:

```text
electrical_input_power = output_torque * consumptionFactor
```

For a linear motor:

```text
electrical_input_power = output_force * consumptionFactor
```

where `output_torque` is returned by `wb_motor_get_torque_feedback`, `output_force` by `wb_motor_get_force_feedback`, and `consumptionFactor` is the `consumptionFactor` field of the `Motor` node.

> **Note:** This is a very simplified model of an electrical motor's energy consumption (and does not work for a motor in a `Track` node), but it is sufficient for most prototyping. A more accurate model can be implemented in the robot controller.

---

## Kinematics Mode

In kinematics mode, the joint acceleration is set to `Motor.acceleration`, unless it is undefined (`-1`) or bigger than `RotationalMotor.maxTorque` / `LinearMotor.maxForce`. In that case the joint acceleration is set to `maxTorque` (rotational) or `maxForce` (linear).

---

## Motor Functions

### `setPosition` / `setVelocity` / `setAcceleration` / `setAvailableForce` / `setAvailableTorque` / `setControlPID` and getters

```python
from controller import Motor

class Motor(Device):
    def setPosition(self, position): ...
    def setVelocity(self, velocity): ...
    def setAcceleration(self, acceleration): ...
    def setAvailableForce(self, force): ...
    def setAvailableTorque(self, torque): ...
    def setControlPID(self, p, i, d): ...
    def getTargetPosition(self): ...
    def getMinPosition(self): ...
    def getMaxPosition(self): ...
    def getVelocity(self): ...
    def getMaxVelocity(self): ...
    def getAcceleration(self): ...
    def getAvailableForce(self): ...
    def getMaxForce(self): ...
    def getAvailableTorque(self): ...
    def getMaxTorque(self): ...
    def getMultiplier(self): ...
```

`setPosition(position)` specifies a new target position for the PID controller. Position is in `[rad]` (rotational) or `[m]` (linear). The call returns immediately (asynchronous); the motion is carried out in the background. The target is reached only if physics allows it (sufficient motor force, no obstacles, external forces, spring force, etc.).

It is also possible to wait for the target position (synchronous), e.g.:

```c
void motor_set_position_sync(WbDeviceTag tag_motor, WbDeviceTag tag_sensor, double target, int delay) {
  const double DELTA = 0.001;  // max tolerated difference
  wb_motor_set_position(tag_motor, target);
  wb_position_sensor_enable(tag_sensor, TIME_STEP);
  double effective;  // effective position
  do {
    if (wb_robot_step(TIME_STEP) == -1)
      break;
    delay -= TIME_STEP;
    effective = wb_position_sensor_get_value(tag_sensor);
  } while (fabs(target - effective) > DELTA && delay > 0);
  wb_position_sensor_disable(tag_sensor);
}
```

Use `INFINITY` as the position argument to enable endless rotational (or linear) motion. Current velocity, acceleration and motor force/torque are taken into account, so `wb_motor_set_velocity` can control the speed:

```c
// velocity control
wb_motor_set_position(tag, INFINITY);
wb_motor_set_velocity(tag, desired_speed);  // rad/s
```

> **Note:** In C++ use `std::numeric_limits<double>::infinity()`; in Java `Double.POSITIVE_INFINITY`; in Python `float('+inf')`; in MATLAB `inf`.

`getTargetPosition()` returns the argument of the last `setPosition` call.

`setVelocity(velocity)` specifies the velocity the motor should reach while moving to the target, in `[rad/s]` (rotational) or `[m/s]` (linear). The motor accelerates (using the specified acceleration) until the target velocity is reached. The argument cannot exceed `maxVelocity`. `getVelocity()` retrieves the set velocity; `getMaxVelocity()` returns the `maxVelocity` limit. If velocity is not explicitly set, both return the same value.

`setAcceleration(acceleration)` specifies the acceleration the PID controller uses to reach the specified velocity, in `[rad/s²]` or `[m/s²]`. An infinite acceleration is obtained by passing `-1`. This overwrites the `acceleration` field and can be retrieved with `getAcceleration()`.

`setAvailableForce(force)` / `setAvailableTorque(torque)` specify the maximum force/torque available to carry out the requested motion. Force is in `[N]`, torque in `[N·m]`. The value cannot exceed `maxForce` / `maxTorque`. Retrieved with `getAvailableForce()` / `getAvailableTorque()`; limits with `getMaxForce()` / `getMaxTorque()`. If not explicitly set, the available and max values return the same value.

`setControlPID(p, i, d)` changes the PID gains, used to compute `Vc` from the current position `Pc` and target `Pt`. With a small P, a long time is needed to reach the target; too large a P can make the system unstable. Defaults are given by the `controlPID` field.

`getMinPosition()` / `getMaxPosition()` return the `minPosition` / `maxPosition` fields, in `[rad]` or `[m]`.

`getMultiplier()` returns the `multiplier` value of the motor.

### Force / torque feedback

```python
from controller import Motor

class Motor(Device):
    def enableForceFeedback(self, samplingPeriod): ...
    def disableForceFeedback(self): ...
    def getForceFeedbackSamplingPeriod(self): ...
    def getForceFeedback(self): ...
    def enableTorqueFeedback(self, samplingPeriod): ...
    def disableTorqueFeedback(self): ...
    def getTorqueFeedbackSamplingPeriod(self): ...
    def getTorqueFeedback(self): ...
```

`enableForceFeedback(samplingPeriod)` / `enableTorqueFeedback(samplingPeriod)` activate force/torque feedback. The result is retrieved with `getForceFeedback()` / `getTorqueFeedback()`. `samplingPeriod` is in **milliseconds**; the first measurement is available after the first sampling period.

`getForceFeedback()` / `getTorqueFeedback()` return the most recent motor force/torque measurement — the amount currently used by the motor to achieve the desired motion or hold position. For a rotational motor the value is a torque in `[N·m]`; for a linear motor it is a force in `[N]`. The value is an approximation computed by the physics engine and may be inaccurate. It normally does not exceed the available motor force/torque set with `wb_motor_set_force` / `wb_motor_set_torque`; the default is provided by `maxForce` / `maxTorque`.

This measures only the current motor force/torque; other internal/external forces are ignored. In particular it does **not** measure:

- spring and damping forces (when `springConstant` or `dampingConstant` are non-zero);
- the force specified with `wb_motor_set_force` / `wb_motor_set_torque`;
- constraint forces/torques that restrict the motion to one degree of freedom (only forces/torques applied in the DOF are considered).

These functions apply only to physics-based simulations, so the `physics` and `boundingObject` fields of related `Solid` nodes must be defined. They do not work for `Motor` nodes powering a `Track` node.

If feedback was not previously enabled, the return value is undefined.

`getForceFeedbackSamplingPeriod()` / `getTorqueFeedbackSamplingPeriod()` return the period given to the enable function, or `0` if disabled.

### `setForce` / `setTorque`

```python
from controller import Motor

class Motor(Device):
    def setForce(self, force): ...
    def setTorque(self, torque): ...
```

Direct force/torque control. As an alternative to the PID controller, these functions specify the force/torque applied by a motor. They bypass the PID controller and ODE joint motors and add the force directly to the physics simulation, allowing custom controllers (e.g. a PID controller). Invoking them automatically resets the force previously added by the PID controller.

For a rotational motor, `torque` is in `[N·m]` around the motor rotation axis. For a linear motor, `force` is in `[N]` along the sliding axis. A positive force/torque moves the bodies in the positive direction (the direction of increasing motor position). The specified value cannot exceed the currently available force/torque (`maxForce` / `maxTorque` or `wb_motor_set_available_force` / `..._torque`).

This applies only to physics-based simulation, so the `physics` and `boundingObject` fields of the `Motor` node must be defined.

It can also be used to implement springs or dampers with controllable properties (see `projects/samples/howto/force_control/worlds/force_control.wbt`).

### `getType`

```python
from controller import Motor

class Motor(Device):
    ROTATIONAL, LINEAR

    def getType(self): ...
```

Returns the motor type defined by the `type` field.

| `Motor.type` | Return value |
|---|---|
| `"rotational"` | `WB_ROTATIONAL` |
| `"linear"` | `WB_LINEAR` |

### `getBrake` / `getPositionSensor`

```python
from controller import Motor, Brake, PositionSensor

class Motor(Device):
    def getBrake(self): ...
    def getPositionSensor(self): ...
```

`getBrake()` and `getPositionSensor()` return the `Brake` and `PositionSensor` instances defined in the same `Joint` (or `Track`) `device` field. If none is defined, they return `0`.
