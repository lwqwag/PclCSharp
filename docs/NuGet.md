# PclCSharp

.NET bindings for [PCL](https://pointclouds.org/) (Point Cloud Library) on Windows x64.

## Packages

| Package | Contents |
| --- | --- |
| `PclCSharp.Runtime.win-x64` | PCL, VTK, Boost, FLANN and the remaining native runtime DLLs (184 files, ~33 MB), plus the third-party license notices. It has no usable API of its own. |
| `PclCSharp.PointCloud` | `PclCSharp.PointCloud.dll` (net48, net8.0), `PclCSharp.Native.PointCloud.dll`, and a dependency on `PclCSharp.Runtime.win-x64` |
| `PclCSharp.Algorithms` | `PclCSharp.Algorithms.dll` (net48, net8.0) and `PclCSharp.Native.Algorithms.dll`; depends on `PclCSharp.PointCloud` |

## Install

```powershell
dotnet add package PclCSharp.Algorithms
```

Installing `PclCSharp.Algorithms` pulls in the point cloud library and the
runtime package transitively. The native wrappers and the PCL/VTK runtime DLLs
are copied to the application output directory, so no extra setup is needed.

Both managed libraries target `net48` and `net8.0`, platform **x64 only**.

## Native PCL/VTK runtime

The runtime is redistributed by `PclCSharp.Runtime.win-x64` (about 33 MB as a
NuGet package). It is a dependency of `PclCSharp.PointCloud`, so a normal
package install is enough.

If you do not use NuGet, the same DLLs are attached to every GitHub release as
`runtime-<version>-win-x64.zip`. Extract them next to your application output
directory (the folder that already contains `PclCSharp.Native.Algorithms.dll`).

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

The bundled third-party binaries keep their upstream licenses; the texts are
included in `PclCSharp.Runtime.win-x64` under `licenses/` and indexed by
`THIRD-PARTY-NOTICES.md`.
