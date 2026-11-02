# Lidar

> Derived from **Device** and **Solid**.

```vrml
Lidar {
  SFFloat  tiltAngle            0.0            # [-pi/2, pi/2]
  SFInt32  horizontalResolution 512            # [0, inf)
  SFFloat  fieldOfView          1.5708         # [0, 2*pi]
  SFFloat  verticalFieldOfView  0.2            # [0, pi]
  SFInt32  numberOfLayers       4              # [0, inf)
  SFFloat  near                 0.01           # [0, inf)
  SFFloat  minRange             0.01           # [near, inf)
  SFFloat  maxRange             1.0            # [minRange, inf)
  SFString type                 "fixed"        # {"fixed", "rotating"}
  SFString projection           "cylindrical"  # {"planar", "cylindrical"}
  SFFloat  noise                0.0            # [0, inf)
  SFFloat  resolution           -1.0           # {-1, [0, inf)}
  SFFloat  defaultFrequency     10             # [minFrequency, maxFrequency]
  SFFloat  minFrequency         1              # [0, maxFrequency)
  SFFloat  maxFrequency         25             # [minFrequency, inf)
  SFNode   rotatingHead         NULL           # {Solid (or derived), PROTO}
}
```

## Index

- [Description](#description)
- [WbLidarPoint](#wblidarpoint)
- [Field Summary](#field-summary)
- [Rotating Lidar](#rotating-lidar)
- [Lidar Functions](#lidar-functions)
  - [`enable` / `disable` / `getSamplingPeriod`](#enabledisablegetsamplingperiod)
  - [`enablePointCloud` / `disablePointCloud` / `isPointCloudEnabled`](#enablepointclouddisablepointcloudispointcloudenabled)
  - [`getRangeImage` / `getLayerRangeImage`](#getrangeimage--getlayerrangeimage)
  - [`getPointCloud` / `getLayerPointCloud` / `getNumberOfPoints`](#getpointcloud--getlayerpointcloud--getnumberofpoints)
  - [`getFrequency` / `setFrequency`](#getfrequency--setfrequency)
  - [`getHorizontalResolution` / `getNumberOfLayers`](#gethorizontalresolution--getnumberoflayers)
  - [`getMinFrequency` / `getMaxFrequency`](#getminfrequency--getmaxfrequency)
  - [`getFov` / `getVerticalFov`](#getfov--getverticalfov)
  - [`getMinRange` / `getMaxRange`](#getminrange--getmaxrange)

---

## Description

The **Lidar** node models a robot's on-board lidar (laser scanner).

It measures depth information (in meters) from an OpenGL rendering, like the `RangeFinder` node. Whereas a `RangeFinder` simulates a depth camera (e.g. a Kinect), the `Lidar` simulates laser scans. The main difference is that with a `RangeFinder` the vertical field of view is imposed by the image size (square pixels), while with a `Lidar` the pixel lines (laser scan) are extracted from the depth buffer.

Lidar detects semi-transparent objects as if they were not transparent. An object is semi-transparent if its texture has an alpha channel or if its `Material.transparency` field is not equal to 1.

By default the `Lidar` outputs depth values in an array, ordered from left to right and from the top to the bottom layer (like a `RangeFinder`). The point cloud mode can additionally be enabled with `wb_lidar_enable_point_cloud`; you can then call `wb_lidar_get_point_cloud` to get the output as a point cloud (array of points).

> **Note:** The point cloud mode is computationally expensive and can slow down the simulation.

---

## WbLidarPoint

A point of the lidar point cloud is defined as:

```python
from controller import LidarPoint

class LidarPoint:
    @property
    x, y, z, layer_id, time
```

The X, Y and Z coordinates are relative to the `Lidar` node origin. `layer_id` specifies to which layer the point belongs (0 to `numberOfLayers - 1`). `time` specifies the exact acquisition time of the point. With lidar devices, points are not acquired at the exact same time but sequentially.

---

## Field Summary

- **`tiltAngle`** — tilt angle of the sensor (rotation around the x-axis of the `Lidar` node).
- **`horizontalResolution`** — number of points returned by layers.
- **`fieldOfView`** — horizontal field of view angle. Limited to `0..π` radians if `projection` is `"planar"`, otherwise no upper limit.
- **`verticalFieldOfView`** — vertical repartition of the layers (angle between first and last layer).
- **`numberOfLayers`** — number of layers (number of lasers).
- **`near`** — distance from the internal depth camera to the near clipping plane. Objects closer than `near` are not detected. This plane is parallel to the camera retina. `near` determines the precision of the OpenGL depth buffer; too big a value produces underestimated distances. A typical good value is just big enough so the lidar object shape is not visible. See the frustum section of the `Camera` node.
- **`minRange`** — minimum range. Objects closer than `minRange` are not detected (but still occlude other objects). If the range is smaller than `minRange`, infinity is returned.
- **`maxRange`** — distance between the lidar and the far clipping plane of the OpenGL view frustum. Defines the maximum range (in meters) and thus the maximum possible range image value. If the range is bigger than `maxRange`, infinity is returned.
- **`type`** — `'fixed'` or `'rotating'`; defines if the lidar has a rotating or fixed head.
- **`projection`** — switch between planar or cylindrical projection. Cylindrical is highly recommended for fixed-head lidars. The `"spherical"` projection is not available for a lidar. See the projections section of the `Camera` node.
- **`noise`** — if greater than `0.0`, Gaussian noise is added to each depth value. `0.0` means no noise (saves computation time). `1.0` corresponds to Gaussian noise with a standard deviation of `maxRange` meters.
- **`resolution`** — depth resolution, the smallest depth difference measurable. `-1` (default) means infinite resolution. Accepts values in `(0.0, inf)`.
- **`defaultFrequency`** — default rotation frequency (Hz) of the head when `type` is `'rotating'`. Must be between `minFrequency` and `maxFrequency`.
- **`minFrequency`** — minimum rotation frequency (Hz) when `type` is `'rotating'`.
- **`maxFrequency`** — maximum rotation frequency (Hz) when `type` is `'rotating'`.
- **`rotatingHead`** — node defining the rotating head of the lidar.

> **Note:** To be simulated, `numberOfLayers`, `verticalFieldOfView`, `horizontalResolution` and `fieldOfView` must satisfy:
>
> ```text
> numberOfLayers < verticalFieldOfView * horizontalResolution / fieldOfView
> ```
>
> In case of a `'rotating'` lidar, the `fieldOfView` term is replaced by `2 * π`.

---

## Rotating Lidar

A lidar is **rotating** if its `type` field is `'rotating'`. The node in `rotatingHead` then rotates along the y-axis at `defaultFrequency`. Rotation starts as soon as the lidar is enabled. The internal depth camera is attached to this node and rotates along the y-axis too.

> **Note:** The internal depth camera uses the horizontal field of view defined in `fieldOfView`, but since it rotates the actual field of view is `2 * π`.

> **Note:** If the resulting point cloud of a rotating lidar looks distorted, you probably need to reduce the simulation time step.

---

## Lidar Functions

### `enable` / `disable` / `getSamplingPeriod`

```python
from controller import Lidar

class Lidar(Device):
    def enable(self, samplingPeriod): ...
    def disable(self): ...
    def getSamplingPeriod(self): ...
```

`enable(samplingPeriod)` enables lidar updates. Once enabled, range images are copied from GPU to CPU memory at each time step, regardless of `wb_lidar_get_range_image` calls. `samplingPeriod` is in **milliseconds**; the first measurement is available only after the first sampling period has elapsed.

`disable()` turns the lidar off, saving computation time.

`getSamplingPeriod()` returns the period passed to `enable`, or `0` if the device is disabled.

### `enablePointCloud` / `disablePointCloud` / `isPointCloudEnabled`

```python
from controller import Lidar

class Lidar(Device):
    def enablePointCloud(self): ...
    def disablePointCloud(self): ...
    def isPointCloudEnabled(self): ...
```

`enablePointCloud()` enables point cloud updates; the point cloud array is then updated with the same sampling period as the range image.

`disablePointCloud()` disables point cloud updates.

`isPointCloudEnabled()` returns `True` if point cloud updates are enabled, `False` otherwise.

> **Note:** Enabling the point cloud is not enough to get the point cloud array: the lidar must first be enabled with `wb_lidar_enable`.

### `getRangeImage` / `getLayerRangeImage`

```python
from controller import Lidar

class Lidar(Device):
    def getRangeImage(self): ...
    def getLayerRangeImage(self, layer): ...
```

`getRangeImage()` reads the contents of the last range image grabbed by the lidar. It should not be called if the lidar was in point cloud mode during the most recent step.

The range image is computed from the OpenGL depth buffer, coded as an array of single-precision floats corresponding to the range value of each pixel. Precision decreases with distance from the near clipping plane. Pixels are stored in scan lines running left to right and from first to last layer.

The returned memory chunk must not be freed (managed internally). Its contents may change between `wb_robot_step_begin` and `wb_robot_step_end`; copy it before the step if you need to access it during a step.

Size in bytes:

```text
size = lidar_horizontal_resolution * lidar_number_of_layers * sizeof(float)
```

Attempting to read outside the memory chunk causes an error.

`getLayerRangeImage(layer)` is a convenient way to get the sub-range image associated with one layer.

> **Note [Python]:** `Lidar` has two methods for the lidar image. `getRangeImage` returns a one-dimensional list of floats, while `getRangeImageArray` returns a two-dimensional list of floats. Their content is identical.

### `getPointCloud` / `getLayerPointCloud` / `getNumberOfPoints`

```python
from controller import Lidar

class Lidar(Device):
    def getPointCloud(self, data_type='list'): ...
    def getLayerPointCloud(self, layer, data_type='list'): ...
    def getNumberOfPoints(self): ...
```

`getPointCloud()` returns a pointer to the point cloud array; each point is a `WbLidarPoint`. It should not be called unless the lidar was in point cloud mode during the most recent step. The returned memory must not be freed (managed internally).

Size in bytes:

```text
size = lidar_number_of_points * sizeof(WbLidarPoint)
```

Reading outside the chunk causes an error. Contents may change between `wb_robot_step_begin` and `wb_robot_step_end`; copy before the step if needed.

`getLayerPointCloud(layer)` is a convenient way to get the sub point cloud associated with one layer.

`getNumberOfPoints()` returns the total number of points in the cloud (each layer is assumed to have the same number of points).

> **Note [Python]:** `getPointCloud` and `getLayerPointCloud` have a `data_type` parameter: `list` (default) or `buffer`. With `list`, a list of points is returned (slow, creates objects). With `buffer`, a `bytearray` is returned (fast, no memory copy).

### `getFrequency` / `setFrequency`

```python
from controller import Lidar

class Lidar(Device):
    def getFrequency(self): ...
    def setFrequency(self, frequency): ...
```

`getFrequency()` returns the current rotating frequency of the lidar head (rotating lidar).

`setFrequency(frequency)` sets the current rotating frequency. `frequency` must be in `[minFrequency, maxFrequency]`.

### `getHorizontalResolution` / `getNumberOfLayers`

```python
from controller import Lidar

class Lidar(Device):
    def getHorizontalResolution(self): ...
    def getNumberOfLayers(self): ...
```

Return the horizontal resolution and the number of layers of the lidar.

### `getMinFrequency` / `getMaxFrequency`

```python
from controller import Lidar

class Lidar(Device):
    def getMinFrequency(self): ...
    def getMaxFrequency(self): ...
```

Return respectively the minimum and maximum allowed rotating frequency of the head (rotating lidar).

### `getFov` / `getVerticalFov`

```python
from controller import Lidar

class Lidar(Device):
    def getFov(self): ...
    def getVerticalFov(self): ...
```

Return respectively the horizontal and vertical field of view of the lidar.

### `getMinRange` / `getMaxRange`

```python
from controller import Lidar

class Lidar(Device):
    def getMinRange(self): ...
    def getMaxRange(self): ...
```

Return respectively the minimum and maximum range of the lidar.
