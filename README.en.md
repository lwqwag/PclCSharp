# PclCSharp

[简体中文](README.md) | English

[![NuGet](https://img.shields.io/nuget/vpre/PclCSharp.Algorithms?label=NuGet)](https://www.nuget.org/packages/PclCSharp.Algorithms) [![Build](https://github.com/lwqwag/PclCSharp/actions/workflows/build.yml/badge.svg?branch=main)](https://github.com/lwqwag/PclCSharp/actions/workflows/build.yml)

PclCSharp provides .NET bindings for [PCL (Point Cloud Library)](https://pointclouds.org/) on **Windows 10/11 x64**. The repository contains a C++ wrapper layer, managed libraries, a WPF Helix sample, native unit tests, and NuGet packages that ship the PCL/VTK runtime.

- Target frameworks: `net48`, `net8.0`
- PCL: CI pins vcpkg `2026.04.27` and builds PCL **1.15.1** (`pcl[vtk]`, release-only triplet)
- See [NuGet](https://www.nuget.org/packages/PclCSharp.Algorithms) for published versions.
- The [roadmap](docs/Roadmap.md) (in Chinese) tracks release targets, planned features and acceptance criteria.
- License: GPL-3.0-only

## Features

| Area | Capabilities |
| --- | --- |
| Point types | `PointCloudXYZ`, `PointCloudXYZI`, `PointCloudXYZRGB`, `PointCloudXYZRGBA`, `PointCloudNormal`, `PointCloudPointNormal`, `PointCloudWithRange` (PCD/PLY range IO), `PointIndices`; `Narf36` value type |
| Point access | All seven clouds support readonly point structs, indexers, `Add`, `AddRange`, `ToArray` and `CopyTo`. .NET 8 also supports span overloads. |
| Version | `PclInfo.Version`, `Major`/`Minor`/`Revision`, `VersionNumber` |
| Range images | `RangeImage.FromPointCloud`, `Width`/`Height`, `GetRanges`, `GetPoint`; `RangeImageBorderExtractor`, `NarfKeypoint`, `NarfDescriptor`; `RangeImageVisualizer` (native VTK window) |
| File IO | Read PCD/PLY/TXT point clouds, write PCD/PLY; read/write OBJ/PLY/STL meshes; `PcdFields` reads, adds, updates and removes arbitrary PCD fields and writes them back (intensity, rgb, normals, custom fields) |
| Filters | non-finite removal, CropBox, random sampling, index extraction, plane projection; uniform/voxel/approximate voxel downsampling; pass-through, statistical/radius outlier removal (with `negative`), sigma filter; field-preserving voxel/statistical/radius/pass-through/CropBox overloads for XYZI/RGB/RGBA/PointNormal; bilateral filtering for XYZI; conditional filtering via PointCondition + Filter.ConditionalRemoval |
| Features and keypoints | normals (all points, index subsets, integral-image ordered clouds), FPFH (33), PFH (125), SHOT (352), BOARD reference frames; ISS and UniformSampling keypoints; [parallel normals, FPFH, and SHOT](docs/Algorithms.md#并行特征估计) |
| Recognition | [Keypoint SHOT352 matching, BOARD, Hough / GC grouping and global hypothesis verification](docs/Algorithms.md#shot--board-与对应关系分组), `IsmModel`, `IsmVoteList`, `ImplicitShapeModel.Train/Classify`, `Histogram153` |
| Registration | ICP, GICP, NDT, [FPFH-based global alignment and ICP refinement](docs/Algorithms.md#无初值粗配准与-icp-精配准), [curvature-weighted nonlinear ICP and incremental registration](docs/Algorithms.md#多帧增量配准) |
| Segmentation and fitting | Ground extraction, region growing, Euclidean clustering, plane/line/sphere RANSAC, normal-based planes and cylinders, [2D/3D circles and cones](docs/Algorithms.md#圆与圆锥拟合) |
| Surface | MLS smoothing, convex/concave hull, [B-spline surface and curve](docs/Algorithms.md#b-样条曲面与曲线) |
| Geometry | 4×4 rigid transforms, concatenation (XYZ and field-preserving typed overloads), organized clouds, reusable KdTree/Octree indexes, [subset queries](docs/Algorithms.md#子集搜索), voxel search, [octree change detection](docs/Algorithms.md#八叉树变化检测) |
| [Octree compression](docs/Algorithms.md#八叉树点云压缩) | Stateful lossy XYZ and XYZRGBA encoding and decoding with three profiles, key frames and reset |
| Visualization | Standalone `PCLVisualizer`, `CloudViewer`, `PCLPlotter` and `RangeImageVisualizer`. Embedded [WPF VtkView](src/managed/PclCSharp.Wpf) for XYZ clouds, range images and .vtk/.vtp PolyData, plus a HelixToolkit sample. |

NuGet packages:

| Package | Contents |
| --- | --- |
| `PclCSharp.Runtime.win-x64` | Native PCL, VTK, Boost, FLANN and other runtime DLLs (about 33 MB, 184 files) plus third-party licenses |
| `PclCSharp.PointCloud` | `PclCSharp.PointCloud.dll`, `PclCSharp.Native.PointCloud.dll`; depends on the runtime package |
| `PclCSharp.Algorithms` | `PclCSharp.Algorithms.dll`, `PclCSharp.Native.Algorithms.dll`; depends on the point cloud package |
| `PclCSharp.Wpf` | Embedded `VtkView` control for .NET 8 WPF on Windows x64. Depends on Algorithms. |

## Install

```powershell
dotnet add package PclCSharp.Algorithms --prerelease
```

Installing `PclCSharp.Algorithms` brings in the point cloud library and the runtime package transitively. Native DLLs are copied to the application output directory; no separate PCL installation is required. **x64 only.**

For a `net8.0-windows` WPF app, install just the viewer package. It includes Algorithms and its dependencies transitively.

```powershell
dotnet add package PclCSharp.Wpf --prerelease
```

## Quick start

```csharp
using System.IO;
using PclCSharp;
using PointCloudSharp;

var source = new PointCloudXYZ();
if (Io.loadPcdFile("source.pcd", source.PointCloudXYZPointer) == 0)
    throw new IOException("Failed to load source.pcd");

var filtered = new PointCloudXYZ();
Filter.RemoveNonFinite(source, filtered);

PointNormal[] normals = Features.EstimateNormals(filtered, radius: 0.05);
using (PointCloudNormal normalCloud = normals.ToPointCloudNormal())
    normalCloud.Save("normals.pcd", binary: true);

using (var mesh = PolygonMesh.Load("model.stl"))
{
    PointCloudXYZ vertices = mesh.GetVertices();
    int[][] polygons = mesh.GetPolygons();
}

var moved = new PointCloudXYZ();
Transforms.Apply(filtered, moved, new float[]
{
    1, 0, 0, 0.1f,
    0, 1, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1
});
```

The detailed API reference is in [docs/Algorithms.md](docs/Algorithms.md) (currently Chinese). NuGet notes are in [docs/NuGet.md](docs/NuGet.md).

## Build

Requirements:

- Windows x64
- Visual Studio 2022 (or Build Tools) with the C++ toolchain
- CMake 3.20+, Ninja, Git
- .NET 8 SDK (for the `net48` / `net8.0` managed libraries and the WPF sample)
- vcpkg (the script can fetch it; `-VcpkgRoot` points at an existing installation)

```powershell
# First build: install dependencies, then build native and managed layers
.\build.ps1 -VcpkgRoot D:\pkg -VcpkgTriplet x64-windows-release

# Skip dependency installation once vcpkg is populated
.\build.ps1 -SkipInstallDeps -VcpkgTriplet x64-windows-release
```

The default triplet is `x64-windows` (Debug and Release). CI uses the custom `x64-windows-release` triplet to skip the slow and unstable VTK Debug build. The script adds `tools/vcpkg/triplets` as an overlay automatically.

Managed-only build:

```powershell
dotnet build PclCSharp.sln -c Release -p:Platform=x64
```

Run the 38 native tests and the managed tests for .NET Framework 4.8 and .NET 8.

```powershell
ctest --test-dir build -C Release --output-on-failure -L native
./tests/PointBufferSmoke/run.ps1
./tests/AlgorithmSmoke/run.ps1
```

See [docs/BuildWithVcpkg.md](docs/BuildWithVcpkg.md) for prerequisites and troubleshooting (currently Chinese).

## Repository layout

| Path | Contents |
| --- | --- |
| [`PclCSharp.sln`](PclCSharp.sln) | Solution for the managed libraries, runtime package and samples |
| [`src/managed`](src/managed) | SDK-style managed projects: Runtime, PointCloud, Algorithms |
| [`src/native`](src/native) | CMake native point-cloud storage and algorithm implementations |
| [`samples/WpfHelixDemo`](samples/WpfHelixDemo) | WPF + HelixToolkit point-cloud viewer and algorithm demo |
| [`samples/InteractiveIcpDemo`](samples/InteractiveIcpDemo) | Step-by-step ICP and frame registration in a standalone PCL window |
| [`samples/PlaneClusterDemo`](samples/PlaneClusterDemo) | Plane removal, Euclidean clustering, and verified PCD export |
| [`samples/data`](samples/data) | Sample PCD/PLY/OBJ/STL/TXT data |
| [`tests/native`](tests/native) | C++ unit tests |
| [`tools/ci`](tools/ci) | Runtime DLL and license collection scripts |
| [`docs`](docs) | API, build, release and NuGet documentation |

## Release

- `.github/workflows/build.yml`: builds and runs native tests on pushes to `main` and pull requests.
- `.github/workflows/publish.yml`: on a `v*.*.*` tag, builds, tests, packs the four NuGet packages, creates a GitHub release, and publishes through NuGet trusted publishing (OIDC).
- Local packaging uses `pack.ps1` to produce runtime/lib/demo zips.

See [docs/Release.md](docs/Release.md) (currently Chinese).

## Known limitations

- Windows x64 only; no Linux/macOS build.
- Standalone windows require PCL's `visualization` module. The cloud viewers currently support XYZ and XYZRGB and expose a subset of PCL's callbacks. Use `PclCSharp.Wpf` and `VtkView` to embed point clouds or range images in WPF.
- OpenNI and OpenNI2 device capture are out of scope. The current build excludes `on_nurbs`.
- Conditional filter fields are limited to the fields registered by PCL (for example x/y/z, intensity and normal fields); r/g/b/a are not separate RGB/RGBA fields and cannot be compared directly.
- `Filter.ConditionalRemoval` has no `negative` parameter (PCL ConditionalRemoval does not provide one); express the inverse through condition composition.
- High-level algorithm entry points still use `PointCloudXYZ`; `XYZI` / `RGB` / `RGBA` / `PointNormal` add field-preserving overloads for common filters, while other algorithms need conversion. `PointCloudNormal` has no XYZ coordinates and cannot be filtered geometrically.
- The `PointCloudXYZ` overload of `PointClouds.Concatenate` merges coordinates only; the `XYZI` / `RGB` / `RGBA` / `Normal` / `PointNormal` overloads preserve their fields.
- `PcdFields` supports [voxel downsampling and index extraction](docs/Algorithms.md#动态字段滤波) directly. Other algorithms still require typed clouds.
- Native file IO uses narrow-character paths; non-ASCII paths depend on the system ANSI code page. Use a short path or convert explicitly when strict Unicode paths are required.
- STL meshes are triangle-only; other polygons are fan-triangulated when saving STL.

## Credits and license

PclCSharp is independently maintained. The original author is Shu Dengdeng (booksuper); the initial code comes from [booksuper/PclCSharp](https://github.com/booksuper/PclCSharp).

Licensed under **GPL-3.0-only**; see [LICENSE](LICENSE). PCL, VTK, Boost, FLANN and other bundled binaries retain their upstream licenses. Their texts are included in `PclCSharp.Runtime.win-x64` under `licenses/` and indexed by `THIRD-PARTY-NOTICES.md`.
