# Driver Library

The **driver library** provides all the usual functionalities available to a human driving their own car. In Python it is exposed through `vehicle.Driver`.

## Index

- [Constructor](#constructor)
  - `wbu_driver_init`, `wbu_driver_cleanup`, `wbu_driver_step`
- [Steering angle](#steering-angle)
- [Cruising speed](#cruising-speed)
- [Current speed](#current-speed)
- [Throttle](#throttle)
- [Brake intensity](#brake-intensity)
- [Indicator and hazard flashers](#indicator-and-hazard-flashers)
- [Lights](#lights)
- [RPM](#rpm)
- [Gear](#gear)
- [Control mode](#control-mode)
- [Wipers](#wipers)
- [Engine Models](#engine-models)

---

## Constructor

### `wbu_driver_init` / `wbu_driver_cleanup` / `wbu_driver_step`

```python
from vehicle import Driver

class Driver:
    def __init__(self): ...
    def __del__(self): ...
```

These are the equivalent of the `init`, `cleanup` and `step` functions of any regular Robot controller:

- `init` — call at the very beginning of the controller program.
- `cleanup` — call at the end, just before exiting.
- `step` — call in the main loop to run one simulation step.

Unlike the robot `step`, the driver `step` takes no argument: the default time step of the world is used.

---

## Steering angle

```python
from vehicle import Driver

class Driver:
    def setSteeringAngle(self, steeringAngle): ...
    def getSteeringAngle(self): ...
```

`setSteeringAngle(angle)` steers the front wheels according to the **Ackermann geometry** (left and right wheels are not steered with exactly the same angle).

- Angle is in **radians**.
- **Positive** steers right, **negative** steers left.

The right and left angles are computed as:

```text
angle_right = atan(1 / (cot(steering_angle) - trackFront / (2 * wheelbase)))
angle_left  = atan(1 / (cot(steering_angle) + trackFront / (2 * wheelbase)))
```

where `trackFront` and `wheelbase` are parameters of the Car PROTO.

`getSteeringAngle()` returns the current steering angle.

> **Note:** When the left/right steering angles are imposed directly with `wbu_car_set_[right/left]_steering_angle`, the overall steering angle is **not** updated: this function returns zero or the last value set.

---

## Cruising speed

```python
from vehicle import Driver

class Driver:
    def setCruisingSpeed(self, speed): ...
    def getTargetCruisingSpeed(self): ...
```

`setCruisingSpeed(speed)` activates **cruising-speed control**. The rotational speed of the wheels is forced (respecting the geometric differential constraint) so the car moves at the given speed, in **kilometers per hour**.

When cruising-speed control is enabled, the speed is applied directly to the wheels **without any engine model simulation**, so calls such as `wbu_driver_get_rpm` will raise an error. Acceleration is computed from the `time0To100` field of the Car PROTO.

`getTargetCruisingSpeed()` returns the target cruising speed (the argument of the last `setCruisingSpeed` call).

---

## Current speed

```python
from vehicle import Driver

class Driver:
    def getCurrentSpeed(self): ...
```

Returns the current speed of the car in **kilometers per hour**, estimated from the rotational speed of the actuated wheels and their respective radii.

---

## Throttle

```python
from vehicle import Driver

class Driver:
    def setThrottle(self, throttle): ...
    def getThrottle(self): ...
```

`setThrottle(throttle)` controls the car **in torque**; it sets the throttle state.

- Value between `0.0` and `1.0`.
- `0` → 0% of the engine output torque sent to the wheels.
- `1.0` → 100% of the engine output torque sent to the wheels.

See [Engine Models](#engine-models) for how output torque is computed.

`getThrottle()` returns the throttle state (the argument of the last `setThrottle` call).

---

## Brake intensity

```python
from vehicle import Driver

class Driver:
    def setBrakeIntensity(self, intensity): ...
    def getBrakeIntensity(self): ...
```

`setBrakeIntensity(intensity)` brakes the car by increasing the `dampingConstant` of each of the four wheel rotational joints.

- Value between `0.0` and `1.0`.
- `0` → no damping added (no braking).
- `1` → the Car PROTO `brakeCoefficient` is applied to each joint's `dampingConstant` (linearly interpolated between `0` and `brakeCoefficient` in between).

`getBrakeIntensity()` returns the current brake intensity (the argument of the last `setBrakeIntensity` call).

---

## Indicator and hazard flashers

```python
from vehicle import Driver

class Driver:
    INDICATOR_OFF, INDICATOR_RIGHT, INDICATOR_LEFT

    def setIndicator(self, state): ...
    def getIndicator(self): ...
    def setHazardFlashers(self, state): ...
    def getHazardFlashers(self): ...
```

`setIndicator(state)` sets the indicator using the `WbuDriverIndicatorState` enum: on the right side only, the left side only, or off. `getIndicator()` returns the indicator state.

**WbuDriverIndicatorState**

| Enum | Value |
|------|:-----:|
| `OFF` | 0 |
| `RIGHT` | 1 |
| `LEFT` | 2 |

`setHazardFlashers(state)` switches the hazard flashers on (indicator on both sides) or off. `getHazardFlashers()` returns the hazard flasher state.

---

## Lights

```python
from vehicle import Driver

class Driver:
    def setDippedBeams(self, state): ...
    def setAntifogLights(self, state): ...
    def getDippedBeams(self): ...
    def getAntifogLights(self): ...
```

`setDippedBeams` and `setAntifogLights` enable or disable the dipped beams and the anti-fog lights.

`getDippedBeams` and `getAntifogLights` return the state of the dipped beams or the anti-fog lights.

---

## RPM

```python
from vehicle import Driver

class Driver:
    def getRpm(self): ...
```

Returns the estimated engine rotational speed.

> **Note:** If **cruising-speed control** is enabled, this function returns an error because there is no engine model in that mode.

---

## Gear

```python
from vehicle import Driver

class Driver:
    def setGear(self, gear): ...
    def getGear(self): ...
    def getGearNumber(self): ...
```

`setGear(gear)` sets the engaged gear:

- `-1` → reverse gear.
- `0` → gearbox disengaged (neutral).
- Any other value → must be between `1` and the number of coefficients in the `gearRatio` parameter of the Car PROTO.

`getGear()` returns the currently engaged gear.

`getGearNumber()` returns the number of available gears (including the reverse gear).

---

## Control mode

```python
from vehicle import Driver

class Driver:
    SPEED, TORQUE

    def getControlMode(self): ...
```

`getControlMode()` returns the current control mode of the car.

**WbuDriverControlMode**

| Enum | Value |
|------|:-----:|
| `SPEED` | 0 |
| `TORQUE` | 1 |

---

## Wipers

```python
from vehicle import Driver

class Driver:
    DOWN, SLOW, NORMAL, FAST

    def setWiperMode(self, mode): ...
    def getWiperMode(self): ...
```

`setWiperMode(mode)` sets various wiper speeds from slow to fast (using `WbuDriverWiperMode`). The slow and normal modes share the same speed, but slow activates the wipers once every few seconds. `getWiperMode()` returns the wipers' mode.

**WbuDriverWiperMode**

| Enum | Value |
|------|:-----:|
| `DOWN` | 0 |
| `SLOW` | 1 |
| `NORMAL` | 2 |
| `FAST` | 3 |

---

## Engine Models

When **torque control** is enabled, at each step the engine output torque is recomputed:

1. The engine rotational speed is estimated from the wheel rotational speed.
2. The output torque is computed (formula depends on the engine type) using the engine rotational speed.
3. The output torque is multiplied by the throttle state and the gearbox coefficient.
4. The torque is distributed (respecting the differential constraint) on the actuated wheels (depending on the car type).

### Combustion Engine

If `a`, `b` and `c` are the values of the `engineFunctionCoefficients` parameter of the Car PROTO:

```text
output_torque = c * rpm² + b * rpm + a
```

> **Note:** If `rpm` is below the `engineMinRPM` parameter, `engineMinRPM` is used instead of the real RPM. If `rpm` is above `engineMaxRPM`, the output torque is `0`.

### Electric Engine

If `maxP` and `maxT` are respectively the `engineMaxPower` and `engineMaxTorque` parameters of the Car PROTO:

```text
output_torque = min(maxT, maxP * 60 / (2 * pi * rpm))
```

### Parallel Hybrid Engine

The output torque is the sum of the two previous models. If the real RPM is below `engineMinRPM`, the combustion engine is switched off.

### Serial Hybrid Engine

This case is very similar to the electric engine model from a simulation point of view; use the **electric model** instead.

### Power-Split Hybrid Engine

If `ratio` and `splitRpm` are respectively the `hybridPowerSplitRatio` and `hybridPowerSplitRPM` parameters of the Car PROTO:

```text
output_torque_c = c * splitRpm² + b * splitRpm + a
output_torque_e = min(maxT, maxP * 60 / (2 * pi * rpm))
output_torque_total = output_torque_e + (1 - ratio) * output_torque_c
```

Here again, if the real RPM is below `engineMinRPM`, the combustion engine is switched off.
