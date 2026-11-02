# Radar

> Derived from **Device** and **Solid**.

```vrml
Radar {
  SFFloat minRange               1       # [0, maxRange)
  SFFloat maxRange               50.0    # (minRange, inf)
  SFFloat horizontalFieldOfView  0.78    # [0, pi]
  SFFloat verticalFieldOfView    0.1     # [0, pi]
  SFFloat minAbsoluteRadialSpeed 0.0     # [0, inf)
  SFFloat minRadialSpeed         1       # [0, maxRadialSpeed]
  SFFloat maxRadialSpeed         -1      # {-1, [minRadialSpeed, inf)}
  SFFloat cellDistance           0.0     # [0, inf)
  SFFloat cellSpeed              0.0     # [0, inf)
  SFFloat rangeNoise             0.0     # [0, inf)
  SFFloat speedNoise             0.0     # [0, inf)
  SFFloat angularNoise           0.0     # [0, inf)
  SFFloat antennaGain            20.0    # (-inf, inf)
  SFFloat frequency              24.0    # [0, inf)
  SFFloat transmittedPower       1.0     # (-inf, inf)
  SFFloat minDetectableSignal    -100    # (-inf, inf)
  SFBool  occlusion              FALSE   # {TRUE, FALSE}
}
```

## Index

- [Description](#description)
- [WbRadarTarget](#wbradartarget)
- [Field Summary](#field-summary)
- [Target Detection](#target-detection)
- [Radar Functions](#radar-functions)
  - [`enable` / `disable` / `getSamplingPeriod`](#enabledisablegetsamplingperiod)
  - [`getMinRange` / `getMaxRange`](#getminrange--getmaxrange)
  - [`getHorizontalFov` / `getVerticalFov`](#gethorizontalfov--getverticalfov)
  - [`getNumberOfTargets`](#getnumberoftargets)
  - [`getTargets`](#gettargets)

---

## Description

The **Radar** node models a radar sensor.

It can be used to measure other solids' distance, angle and relative speed. Any `Solid` node is a potential radar target if its `radarCrossSection` field is greater than `0`.

---

## WbRadarTarget

A radar target is defined as:

```python
from controller import RadarTarget

class RadarTarget:
    @property
    distance, received_power, speed, azimuth
```

- **`distance`** — radial distance between the radar and the target.
- **`received_power`** — power received back by the radar from this target, in **dBm** (see the returned power formulas).
- **`speed`** — speed of the target relative to the radar sensor.
- **`azimuth`** — horizontal angle of the target relative to the radar.

---

## Field Summary

- **`minRange`** — minimum range. Any object closer to the radar than this value will not be seen.
- **`maxRange`** — maximum range. Any object farther than this value will not be seen (even if the returned power is sufficient).
- **`horizontalFieldOfView`** — horizontal field of view of the radar detection frustum.
- **`verticalFieldOfView`** — vertical field of view of the radar detection frustum.
- **`minAbsoluteRadialSpeed`** — minimum absolute radial speed (relative to the radar) for the object to be considered a target.
- **`minRadialSpeed` / `maxRadialSpeed`** — minimum and maximum radial speed (relative to the radar) for the object to be visible. If both are zero (the default), the radial speed limits are deactivated.
- **`cellDistance`** — minimum radial distance between two targets for the radar to distinguish between them.
- **`cellSpeed`** — minimum radial speed difference between two targets for the radar to distinguish between them. A value of `0` means speed is not used to distinguish objects, only distance.
- **`rangeNoise`** — Gaussian noise of the distance measurements.
- **`speedNoise`** — Gaussian noise of the speed measurements.
- **`angularNoise`** — Gaussian noise of the angle measurements.
- **`antennaGain`** — gain of the antenna, in **dBi**.
- **`frequency`** — frequency of the radar, in **GHz**.
- **`transmittedPower`** — power transmitted by the radar, in **dBm**.
- **`minDetectableSignal`** — minimum detectable power, in **dBm**. A returned power lower than this threshold produces no target.
- **`occlusion`** — whether occlusions between the object and the radar should be checked before generating a target. This can become computationally expensive as the number of targets increases.

---

## Target Detection

For each `Solid` node with a `radarCrossSection` greater than `0`, the following pseudo code decides whether a new target is generated:

```c
if (a part of the solid is closer to the radar than maxRange) {
  if (a part of the solid is farther from the radar than minRange) {
    if (object is in the radar detection frustum defined by horizontalFieldOfView and verticalFieldOfView) {
      compute relative radial speed
      if (minRadialSpeed < speed < maxRadialSpeed and abs(speed) > minAbsoluteRadialSpeed) {
        compute returned power
        if (returned power > minDetectableSignal)
          create target
      }
    }
  }
}
if (target created) {
  if (cellSpeed <= 0 and target is closer to another target than cellDistance)
    merge both targets
  else if (cellSpeed > cellSpeed and speed difference between the two target < cellSpeed) {
    if (target is closer to another target than cellDistance)
      merge both targets
  }
}
```

The power returned by the target is computed using the *Received power* formulas (see `radar_received_power.png` in the Webots documentation).

---

## Radar Functions

### `enable` / `disable` / `getSamplingPeriod`

```python
from controller import Radar

class Radar(Device):
    def enable(self, samplingPeriod): ...
    def disable(self): ...
    def getSamplingPeriod(self): ...
```

`enable(samplingPeriod)` enables radar updates. `samplingPeriod` is in **milliseconds**; the first measurement is available only after the first sampling period has elapsed.

`disable()` turns the radar off, saving computation time.

`getSamplingPeriod()` returns the period passed to `enable`, or `0` if the device is disabled.

### `getMinRange` / `getMaxRange`

```python
from controller import Radar

class Radar(Device):
    def getMinRange(self): ...
    def getMaxRange(self): ...
```

Return the minimum and maximum range of the radar.

### `getHorizontalFov` / `getVerticalFov`

```python
from controller import Radar

class Radar(Device):
    def getHorizontalFov(self): ...
    def getVerticalFov(self): ...
```

Return the horizontal and vertical field of view of the radar.

### `getNumberOfTargets`

```python
from controller import Radar

class Radar(Device):
    def getNumberOfTargets(self): ...
```

Returns the number of targets currently seen by the radar.

### `getTargets`

```python
from controller import Radar

class Radar(Device):
    def getTargets(self): ...
```

Returns the targets array. Its size can be obtained with `wb_radar_get_number_of_targets`.
