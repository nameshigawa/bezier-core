# Bezier Core

A small, dependency-free C++17 library for cubic Bezier evaluation, polyline sampling, and spatially accelerated segment queries.

This repository contains the reusable cubic-curve construction and evaluation code used by the BezierGraph After Effects plug-in, developed by nmsgw. The plug-in calls this shared core for its two-point Bezier curve geometry. The sampling and spatial-grid APIs here are reusable utilities; the AE renderer currently has host-specific sampling and grid code of its own. The AE-specific adapter and Adobe SDK integration are not included here. This repository does not include Adobe SDK headers, binaries, project files, or assets. BezierGraph is not an Adobe product and is not affiliated with Adobe.

## Features

- Evaluate a cubic Bezier curve at parameter `t`.
- Construct the plugin's two-point curves with Smoothness, Bend Bias, and directional arc modes.
- Sample a curve into line segments for preview or final-quality rendering.
- Build padded segment bounds and query candidate segments through a uniform spatial grid.
- Find the closest point on a candidate segment.

The grid is a broad-phase acceleration structure: it reduces the number of segment tests for a pixel/sample query. Correctness depends on inserting bounds with padding that covers the queried stroke radius and on querying within the grid's declared world bounds. This standalone grid utility is not the AE renderer's current grid implementation.

## Build and test

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

The API is header-only. Include `bezier_core/bezier_core.hpp` and link the `bezier_core` CMake target, or add `include/` to your include paths.

## Quality and performance

`Sample(curve, segmentCount)` lets the host choose sampling density. Lower counts reduce preparation and query costs but approximate the curve less accurately; higher counts improve fidelity. The uniform grid accelerates candidate lookup when geometry is distributed across the grid. Very dense overlaps can place many segments in the same cell and reduce that advantage.

No After Effects preview-quality policy is embedded here; host applications should select sampling density appropriate to their preview/final quality mode.

## License

MIT. See [LICENSE](LICENSE).

The MIT license applies only to the files in this repository. It does not grant rights to the separate BezierGraph plug-in, Adobe trademarks, or Adobe SDK materials.
