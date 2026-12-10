# PclCSharp

.NET bindings for [PCL](https://pointclouds.org/) (Point Cloud Library) on Windows x64.

The NuGet packages contain the managed libraries and the two thin native
wrappers they call through:

| Package | Contents |
| --- | --- |
| `PclCSharp.PointCloud` | `PclCSharp.PointCloud.dll` (net48, net8.0) and `PclCSharp.Native.PointCloud.dll` |
| `PclCSharp.Algorithms` | `PclCSharp.Algorithms.dll` (net48, net8.0) and `PclCSharp.Native.Algorithms.dll`; depends on `PclCSharp.PointCloud` |

## Install

```powershell
dotnet add package PclCSharp.Algorithms
```

Both libraries target `net48` and `net8.0`, platform **x64 only**.

## Native PCL/VTK runtime

The packages deliberately do not bundle PCL, VTK, Boost, FLANN and friends:
they are roughly 1.9 GB and exceed the nuget.org package size limit. They are
shipped as a separate asset attached to every GitHub release:

1. Download `runtime-<version>-win-x64.zip` from
   [Releases](https://github.com/lwqwag/PclCSharp/releases).
2. Extract the DLLs next to your application output directory (the folder that
   already contains `PclCSharp.Native.Algorithms.dll`).

If you build PCL yourself, make sure `pcl_common.dll`, `pcl_filters.dll`,
`vtkCommonCore-*.dll` and the remaining dependencies are on the application
path. Without them the native wrappers fail to load with `DllNotFoundException`.

## Quick start

```csharp
using PclCSharp;
using PointCloudSharp;

var source = new PointCloudXYZ();
Io.loadPcdFile("source.pcd", source.PointCloudXYZPointer);

var filtered = new PointCloudXYZ();
Filter.RemoveNonFinite(source, filtered);

var normals = Features.EstimateNormals(filtered, radius: 0.05);
```

See the [algorithm reference](https://github.com/lwqwag/PclCSharp/blob/main/docs/Algorithms.md)
for the full API and the [repository](https://github.com/lwqwag/PclCSharp) for
build instructions.

## License

GPL-3.0-only. See [LICENSE](https://github.com/lwqwag/PclCSharp/blob/main/LICENSE).
