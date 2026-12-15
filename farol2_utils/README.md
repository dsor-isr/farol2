# farol2_utils

## Introduction

`farol2_utils` provides shared C++ math, signal-processing, validation, parameter
loading and static-TF helpers. Navigation, controllers, allocation and simulation
use these functions to share numerical conventions and avoid repeating them.

## Functional description

| Utility | Purpose |
| --- | --- |
| Angles | Degree/radian conversion and wrapping to [0, 2π) or [−π, π). |
| Geometry | Rotations, cross-product matrices, offset-point velocity and force-to-wrench conversion. |
| Validation | Named checks for finite values, bounds, dimensions, rotations and positive matrices. |
| Parameter loading | Decode finite ROS double arrays as vectors, diagonal matrices or row-major matrices. |
| [Low-pass filter](docs/low_pass_filter.md) | Smooth scalar signals and estimate first/second derivatives. |
| [Notch filter](docs/notch_filter.md) | Reject a configured frequency using a second-order biquad. |
| [Moving average](docs/moving_average_filter.md) | Average a fixed sample count or time window, optionally handling wrapped radians. |
| [Static TF lookup](docs/tf-and-parameters.md) | Reuse sensor mounts, caching successful transforms. Missing transforms fall back to identity and retry. |

Filters retain history: configure them before stepping and reset when a signal
source or operating context changes. Runtime sampling intervals are seconds;
angle-aware filtering expects radians. Helpers operate in the caller's coordinate
frame; they do not choose NED/body conventions or infer units.

## Configuration

This library has no node or package-owned ROS parameters, so it has no YAML
template. The consuming package exposes any vehicle-specific settings. Filter
configuration uses C++ calls: low-pass cutoff is rad/s; notch frequency is Hz;
moving-average windows are a sample count or seconds. Fixed-step mode uses `Ts`;
variable-step mode takes `dt` with each update. Notch's two-argument `step` always
uses the supplied interval; use its one-argument form for configured fixed Ts.

Link `farol2_utils::farol2_utils` for filters, TF and ROS parameter helpers.
Link `farol2_utils::farol2_utils_geometry` for the Eigen-only angle, geometry and
validation headers. Both require C++17. See the [API reference](docs/farol_utils.md)
for headers, exported targets and usage examples; filter pages explain limits
and reset behavior. Use finite inputs: not every low-level math/filter call checks
NaN or infinity.

## ROS interfaces

There are no package-owned topics, services or actions. `StaticTransformLookup`
creates a TF listener on the caller's node. Parameter helpers declare/read named
parameters on that node and enforce array types and lengths; they do not create
a separate configuration service. See [TF and parameter semantics](docs/tf-and-parameters.md).
