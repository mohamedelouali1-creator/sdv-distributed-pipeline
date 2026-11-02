# Car Library

The **car library** is meant to be used together with the **driver library**. It provides additional information and functions that a normal human driver does not have access to (e.g. changing the blinking period of the indicator or reading the wheel encoders).

> In Python it is exposed through `vehicle.Car`, which inherits from `vehicle.Driver`.

## Index

- [Constructor](#constructor)
  - `wbu_car_init`
  - `wbu_car_cleanup`
- [`getType` / `getEngineType`](#gettype--getenginetype)
- [`setIndicatorPeriod` / `getIndicatorPeriod`](#setindicatorperiod--getindicatorperiod)
- [`getBackwardsLights` / `getBrakeLights`](#getbackwardslights--getbrakelights)
- [Car characteristics](#car-characteristics)
  - `getTrackFront`, `getTrackRear`, `getWheelbase`, `getFrontWheelRadius`, `getRearWheelRadius`
- [`getWheelEncoder` / `getWheelSpeed`](#getwheelencoder--getwheelspeed)
- [`setRightSteeringAngle` / `getRightSteeringAngle` / `setLeftSteeringAngle` / `getLeftSteeringAngle`](#rightleft-steering-angle)
- [`enableLimitedSlipDifferential`](#enablelimitedslipdifferential)
- [`enableIndicatorAutoDisabling`](#enableindicatorautodisabling)

---

## Constructor

### `wbu_car_init` / `wbu_car_cleanup`

```python
from vehicle import Car

class Car(Driver):
    def __init__(self): ...
    def __del__(self): ...
```

These two functions initialize and properly close the car library: the first one should be called at the very beginning of the controller program, the second one at the very end. If you use the **driver library**, you do not need to call them because they are already called from the corresponding driver functions.

---

## `getType` / `getEngineType`

```python
from vehicle import Car

class Car(Driver):
    TRACTION, PROPULSION, FOUR_BY_FOUR
    COMBUSTION_ENGINE, ELECTRIC_ENGINE, PARALLEL_HYBRID_ENGINE, POWER_SPLIT_HYBRID_ENGINE

    def getType(self): ...
    def getEngineType(self): ...
```

Return respectively the type of transmission and the type of engine.

**WbuCarType**

| Enum | Value |
|------|:-----:|
| `WBU_CAR_TRACTION` | 0 |
| `WBU_CAR_PROPULSION` | 1 |
| `WBU_CAR_FOUR_BY_FOUR` | 2 |

**WbuCarEngineType**

| Enum | Value |
|------|:-----:|
| `WBU_CAR_COMBUSTION_ENGINE` | 0 |
| `WBU_CAR_ELECTRIC_ENGINE` | 1 |
| `WBU_CAR_PARALLEL_HYBRID_ENGINE` | 2 |
| `WBU_CAR_POWER_SPLIT_HYBRID_ENGINE` | 3 |

---

## `setIndicatorPeriod` / `getIndicatorPeriod`

```python
from vehicle import Car

class Car(Driver):
    def setIndicatorPeriod(self, period): ...
    def getIndicatorPeriod(self): ...
```

- `setIndicatorPeriod(period)` changes the blinking period of the indicators. The argument is in **seconds**.
- `getIndicatorPeriod()` returns the current blinking period.

---

## `getBackwardsLights` / `getBrakeLights`

```python
from vehicle import Car

class Car(Driver):
    def getBackwardsLights(self): ...
    def getBrakeLights(self): ...
```

Return respectively the state of the backwards lights and the brake lights. These two lights are switched on automatically by the library when appropriate.

---

## Car characteristics

```python
from vehicle import Car

class Car(Driver):
    def getTrackFront(self): ...
    def getTrackRear(self): ...
    def getWheelbase(self): ...
    def getFrontWheelRadius(self): ...
    def getRearWheelRadius(self): ...
```

All these functions provide important physical characteristics of the car.

---

## `getWheelEncoder` / `getWheelSpeed`

```python
from vehicle import Car

class Car(Driver):
    WHEEL_FRONT_RIGHT, WHEEL_FRONT_LEFT, WHEEL_REAR_RIGHT, WHEEL_REAR_LEFT, WHEEL_NB

    def getWheelEncoder(self, wheel_index): ...
    def getWheelSpeed(self, wheel_index): ...
```

- `getWheelEncoder(wheel_index)` returns the state of the wheel encoder (in **radians**).
- `getWheelSpeed(wheel_index)` returns the instantaneous wheel rotational speed (in **radians per second**).

`wheel_index` must match a value of the `WbuCarWheelIndex` enum.

**WbuCarWheelIndex**

| Enum | Value |
|------|:-----:|
| `WBU_CAR_WHEEL_FRONT_RIGHT` | 0 |
| `WBU_CAR_WHEEL_FRONT_LEFT` | 1 |
| `WBU_CAR_WHEEL_REAR_RIGHT` | 2 |
| `WBU_CAR_WHEEL_REAR_LEFT` | 3 |
| `WBU_CAR_WHEEL_NB` | 4 |

---

## Right/Left steering angle

```python
from vehicle import Car

class Car(Driver):
    def setRightSteeringAngle(self, angle): ...
    def getRightSteeringAngle(self): ...
    def setLeftSteeringAngle(self, angle): ...
    def getLeftSteeringAngle(self): ...
```

`setRightSteeringAngle` and `setLeftSteeringAngle` set the steering angle directly for the right and left wheels respectively.

The difference with `wbu_driver_set_steering_angle` is that the latter computes and imposes left/right angles based on the **Ackermann steering geometry** (which can yield different angles for the left and right wheels), whereas these setters specify the angle directly.

`getRightSteeringAngle` and `getLeftSteeringAngle` return the corresponding right/left steering angles, regardless of whether they were set directly or indirectly.

> **Note:** Directly setting the steering angles is useful especially for vehicles controlled in torque. For velocity control it is the user's responsibility to update the left and right speeds when changing the wheel angles, as no automatic adaptation is made (contrary to `wbu_driver_set_steering_angle`, where it does occur automatically).

---

## `enableLimitedSlipDifferential`

```python
from vehicle import Car

class Car(Driver):
    def enableLimitedSlipDifferential(self, enable): ...
```

Enables or disables the limited-slip differential mechanism (enabled by default).

When enabled, at each time step the torque (when control in torque is enabled) is redistributed amongst all the actuated wheels so that they rotate at the same speed (except for the difference due to the geometric differential constraint). When disabled, a slipping wheel will rotate faster than the others.

---

## `enableIndicatorAutoDisabling`

```python
from vehicle import Car

class Car(Driver):
    def enableIndicatorAutoDisabling(self, enable): ...
```

Enables or disables the automatic disabling mechanism of the indicator (enabled by default). When enabled, the indicator is automatically switched off when the car starts steering in the opposite direction to the one indicated.
