# PclCSharp

.NET bindings for [PCL](https://pointclouds.org/) (Point Cloud Library) on Windows x64.

## Packages

| Package | Contents |
| --- | --- |
| `PclCSharp.Runtime.win-x64` | Native PCL, VTK, Boost and FLANN dependencies and third-party license notices |
| `PclCSharp.PointCloud` | `PclCSharp.PointCloud.dll` (net48, net8.0), `PclCSharp.Native.PointCloud.dll`, and a dependency on `PclCSharp.Runtime.win-x64` |
| `PclCSharp.Algorithms` | `PclCSharp.Algorithms.dll` (net48, net8.0) and `PclCSharp.Native.Algorithms.dll`; depends on `PclCSharp.PointCloud` |
| `PclCSharp.Wpf` | `VtkView` for WPF on .NET 8 for Windows x64. Depends on `PclCSharp.Algorithms`. |

## Install

```powershell
dotnet add package PclCSharp.Algorithms --prerelease
```

Installing `PclCSharp.Algorithms` pulls in the point cloud library and the
runtime package transitively. The native wrappers and the PCL/VTK runtime DLLs
are copied to the application output directory, so no extra setup is needed.

## Point buffers

Use the `PointCloudSharp` namespace for the disposable cloud and its readonly point values. The indexer reads or replaces one point. Reuse an array with `CopyTo` to avoid allocating a snapshot for every frame.

```csharp
using (var cloud = new PointCloudSharp.PointCloudXYZ())
{
    cloud.AddRange(new[] { new PointCloudSharp.PointXYZ(1, 2, 3), new PointCloudSharp.PointXYZ(4, 5, 6) });
    cloud[0] = new PointCloudSharp.PointXYZ(7, 8, 9);
    var buffer = new PointCloudSharp.PointXYZ[cloud.Size];
    int count = cloud.CopyTo(buffer);
}
```

## Standalone PCL windows

`PclCSharp.Algorithms` includes `PCLVisualizer` for interactive scenes, `CloudViewer` for quick previews, `PCLPlotter` for curves and histograms, and `RangeImageVisualizer` for range images. Use a Windows desktop with OpenGL. Create, use and dispose each viewer on the same thread.

```csharp
using (var viewer = new PclCSharp.PCLVisualizer("Preview"))
{
    viewer.AddPointCloud(cloud);
    viewer.ResetCamera();
    viewer.Spin();
}
```

## WPF viewer

For a WPF app targeting `net8.0-windows` with `UseWPF` enabled and `PlatformTarget` set to `x64`, install just the viewer package. It brings in Algorithms, PointCloud and the native runtime automatically.

```powershell
dotnet add package PclCSharp.Wpf --prerelease
```

```xml
<Grid xmlns:pcl="clr-namespace:PclCSharp.Wpf;assembly=PclCSharp.Wpf">
    <pcl:VtkView x:Name="Viewport" RenderMode="Offscreen" />
</Grid>
```

After the control loads, call `Viewport.ShowPointCloud(cloud)`, `Viewport.ShowRangeImage(image)` or `Viewport.LoadPolyData("model.vtp")` on the UI thread. Use `Offscreen` for WPF overlays or `Native` for direct rendering in a child window.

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
