# PclCSharp

简体中文 | [English](README.en.md)

[![NuGet](https://img.shields.io/nuget/vpre/PclCSharp.Algorithms?label=NuGet)](https://www.nuget.org/packages/PclCSharp.Algorithms) [![Build](https://github.com/lwqwag/PclCSharp/actions/workflows/build.yml/badge.svg?branch=main)](https://github.com/lwqwag/PclCSharp/actions/workflows/build.yml)

PclCSharp 是 [PCL（Point Cloud Library）](https://pointclouds.org/) 的 .NET 绑定，面向 **Windows 10/11 x64**。仓库包含 C++ 包装层、托管库、WPF Helix 示例和原生单元测试，并以 NuGet 包形式分发 PCL/VTK 运行时。

- 托管库目标框架：`net48`、`net8.0`
- PCL：CI 固定 vcpkg `2026.04.27`，构建 PCL **1.15.1**（`pcl[vtk]`，Release-only triplet）
- 发布版本见 [NuGet](https://www.nuget.org/packages/PclCSharp.Algorithms)。
- [更新计划](docs/Roadmap.md) 列出下一版目标、后续功能和验收条件。
- 许可证：GPL-3.0-only

## 功能概览

| 模块 | 能力 |
| --- | --- |
| 点云类型 | `PointCloudXYZ`、`PointCloudXYZI`、`PointCloudXYZRGB`、`PointCloudXYZRGBA`、`PointCloudNormal`、`PointCloudPointNormal`、`PointCloudWithRange`（PCD/PLY 保留 range）、`PointIndices`；`Narf36` 值类型 |
| [单点与批量读写](docs/Algorithms.md#单点与批量读写) | 七种点云均支持只读单点结构体、索引器、`Add`、`AddRange`、`ToArray` 和 `CopyTo`。.NET 8 还支持 Span 重载。 |
| 版本信息 | `PclInfo.Version`、`Major`/`Minor`/`Revision`、`VersionNumber` |
| 深度图 | `RangeImage.FromPointCloud`、`Width`/`Height`、`GetRanges`、`GetPoint`；`RangeImageBorderExtractor`、`NarfKeypoint`、`NarfDescriptor`；`RangeImageVisualizer`（原生 VTK 窗口） |
| 文件读写 | PCD/PLY/TXT 点云读取，PCD/PLY 点云保存；OBJ/PLY/STL 网格读写；`PcdFields` 读取、添加、修改、删除 PCD 任意字段并写回（intensity、rgb、法线、自定义字段） |
| 滤波 | 非有限点移除、CropBox、随机采样、索引提取、平面投影；均匀/体素/近似体素下采样；直通、统计/半径离群点（支持 negative）、Sigma 滤波；XYZI/RGB/RGBA/PointNormal 提供保留字段的体素/统计/半径/直通/CropBox 重载；XYZI 还支持双边滤波；条件滤波 `PointCondition` + `Filter.ConditionalRemoval` |
| 特征与关键点 | 法线（全量、索引子集、积分图有序点云）、FPFH（33）、PFH（125）、SHOT（352）、BOARD 局部参考系；ISS、UniformSampling 关键点；[并行法线、FPFH 和 SHOT](docs/Algorithms.md#并行特征估计) |
| 识别 | [关键点 SHOT352 匹配、BOARD、Hough / GC 分组与候选位姿验证](docs/Algorithms.md#shot--board-与对应关系分组)、`IsmModel`、`IsmVoteList`、`ImplicitShapeModel.Train/Classify`、`Histogram153` |
| 配准 | ICP、GICP、NDT、[无初值粗配准与 ICP 精配准](docs/Algorithms.md#无初值粗配准与-icp-精配准)、[带曲率权重的非线性 ICP 与多帧增量配准](docs/Algorithms.md#多帧增量配准) |
| 分割与拟合 | 地面提取、区域生长、欧氏聚类、平面/直线/球面 RANSAC、[法线与圆柱分割](docs/Algorithms.md#法线与圆柱分割)、[圆与圆锥拟合](docs/Algorithms.md#圆与圆锥拟合) |
| 曲面 | [MLS 平滑与法线估计](docs/Algorithms.md#mls-平滑与法线估计)、凸包、凹包、[B 样条曲面与曲线](docs/Algorithms.md#b-样条曲面与曲线) |
| 几何操作 | 4×4 刚体变换、点云拼接（XYZ 及带字段类型，保留字段）、有序点云、可复用 KdTree/Octree 索引、体素搜索、[子集搜索](docs/Algorithms.md#子集搜索)、[八叉树变化检测](docs/Algorithms.md#八叉树变化检测) |
| [八叉树压缩](docs/Algorithms.md#八叉树点云压缩) | XYZ、XYZRGBA 连续帧有损编解码，支持三档精度、关键帧与重置 |
| 可视化 | [PCL 独立窗口](docs/Algorithms.md#pcl-可视化窗口)提供 `PCLVisualizer`、`CloudViewer`、`PCLPlotter` 和 `RangeImageVisualizer`。[WPF 内嵌 VTK 控件](docs/Algorithms.md#vtkview)支持原生和离屏渲染、覆盖层、图层管理、点选和框选。 |

NuGet 包结构：

| 包 | 内容 |
| --- | --- |
| `PclCSharp.Runtime.win-x64` | PCL、VTK、Boost、FLANN 等原生运行时 DLL（约 33 MB，184 个文件）及第三方许可证 |
| `PclCSharp.PointCloud` | `PclCSharp.PointCloud.dll`、`PclCSharp.Native.PointCloud.dll`，依赖 Runtime 包 |
| `PclCSharp.Algorithms` | `PclCSharp.Algorithms.dll`、`PclCSharp.Native.Algorithms.dll`，依赖 PointCloud 包 |
| `PclCSharp.Wpf` | .NET 8 Windows x64 的 `VtkView` 控件，依赖 Algorithms 包 |

## 安装

```powershell
dotnet add package PclCSharp.Algorithms --prerelease
```

安装 `PclCSharp.Algorithms` 会传递引入点云库和运行时包；原生 DLL 会复制到应用输出目录，不需要额外安装 PCL。平台仅支持 **x64**。

使用 [WPF 内嵌控件](docs/Algorithms.md#vtkview) 时，在 `net8.0-windows` WPF 项目中只需安装以下包，它会自动引入 Algorithms 及其依赖。

```powershell
dotnet add package PclCSharp.Wpf --prerelease
```

## 快速开始

```csharp
using System.IO;
using PclCSharp;
using PointCloudSharp;

var source = new PointCloudXYZ();
if (Io.loadPcdFile("source.pcd", source.PointCloudXYZPointer) == 0)
    throw new IOException("无法加载 source.pcd");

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

完整 API 和示例见[点云算法接口](docs/Algorithms.md)，NuGet 使用说明见[docs/NuGet.md](docs/NuGet.md)。

## 构建

前置条件：

- Windows x64
- Visual Studio 2022（或 Build Tools）及 C++ 工具链
- CMake 3.20+、Ninja、Git
- .NET 8 SDK（构建 `net48` / `net8.0` 托管库和 WPF 示例）
- vcpkg（脚本可自动拉取；也可用 `-VcpkgRoot` 指定）

```powershell
# 首次构建：安装依赖并构建原生层和托管层
.\build.ps1 -VcpkgRoot D:\pkg -VcpkgTriplet x64-windows-release

# 依赖已安装时可跳过
.\build.ps1 -SkipInstallDeps -VcpkgTriplet x64-windows-release
```

默认 triplet 是 `x64-windows`（同时安装 Debug/Release）；CI 使用自定义的 `x64-windows-release`（只构建 Release，跳过不稳定的 VTK Debug 构建）。构建脚本会自动把 `tools/vcpkg/triplets` 作为 overlay 传入。

只构建托管层：

```powershell
dotnet build PclCSharp.sln -c Release -p:Platform=x64
```

运行 38 个原生用例，以及 .NET Framework 4.8 和 .NET 8 上的点云与算法测试。

```powershell
ctest --test-dir build -C Release --output-on-failure -L native
./tests/PointBufferSmoke/run.ps1
./tests/AlgorithmSmoke/run.ps1
```

更完整的依赖说明和常见问题见[构建文档](docs/BuildWithVcpkg.md)。

## 项目结构

| 路径 | 内容 |
| --- | --- |
| [`PclCSharp.sln`](PclCSharp.sln) | 托管库、运行时包和示例的解决方案 |
| [`src/managed`](src/managed) | SDK 风格托管项目：Runtime、PointCloud、Algorithms |
| [`src/managed/PclCSharp.Wpf`](src/managed/PclCSharp.Wpf) | .NET 8 WPF 控件 `VtkView`，支持 NuGet 和项目引用 |
| [`src/native`](src/native) | CMake 原生点云存储和算法实现 |
| [`samples/WpfHelixDemo`](samples/WpfHelixDemo) | WPF + HelixToolkit 点云查看/算法演示 |
| [`samples/InteractiveIcpDemo`](samples/InteractiveIcpDemo) | PCL 独立窗口的交互式 ICP 和连续帧配准 |
| [`samples/PlaneClusterDemo`](samples/PlaneClusterDemo) | 平面剥离、欧氏聚类和 PCD 导出回读 |
| [`samples/data`](samples/data) | PCD/PLY/OBJ/STL/TXT 示例数据 |
| [`tests/native`](tests/native) | C++ 单元测试 |
| [`tools/ci`](tools/ci) | 运行时 DLL/许可证收集脚本 |
| [`docs`](docs) | API、构建、发布和 NuGet 文档 |

## 发布

- `.github/workflows/build.yml`：推送到 `main` 或提交 PR 时构建并运行原生测试。
- `.github/workflows/publish.yml`：推送 `v*.*.*` tag 时构建、测试、打包四个 NuGet 包、创建 GitHub Release，并通过 NuGet trusted publishing（OIDC）发布。
- 本地打包使用 `pack.ps1`，输出 runtime/lib/demo 三个 zip。

详见[发布流程](docs/Release.md)。

## 已知限制

- 仅支持 Windows x64；没有 Linux/macOS 构建。
- PCL 独立窗口需要启用 `visualization`。点云查看器目前支持 XYZ 和 XYZRGB，未覆盖 PCL 的全部点类型和回调。WPF 内嵌点云或深度图请使用 `PclCSharp.Wpf` 的 `VtkView`。
- OpenNI / OpenNI2 设备采集不在项目范围内。当前构建未启用 `on_nurbs`。
- 条件滤波的可用字段由 PCL 点类型注册字段决定（如 x/y/z、intensity、法线字段）；RGB/RGBA 的 r/g/b/a 不是独立字段，不能直接按通道比较。
- `Filter.ConditionalRemoval` 没有 `negative` 参数（PCL `ConditionalRemoval` 不提供），可通过条件组合表达筛选逻辑。
- 高层算法入口仍以 `PointCloudXYZ` 为主；`XYZI` / `RGB` / `RGBA` / `PointNormal` 额外提供保留字段的常用滤波重载，其他算法需要先转换。`PointCloudNormal` 没有 XYZ 坐标，不能做几何滤波。
- `PointClouds.Concatenate` 的 `PointCloudXYZ` 重载只合并坐标；`XYZI` / `RGB` / `RGBA` / `Normal` / `PointNormal` 重载会保留各自字段。
- `PcdFields` 可直接用于[动态字段滤波](docs/Algorithms.md#动态字段滤波)，支持体素降采样和索引提取。其他算法仍需相应的点云类型。
- 原生文件读写使用窄字符路径；非 ASCII 路径依赖系统 ANSI 代码页。需要严格 Unicode 路径时应先转换或使用短路径。
- STL 网格只支持三角形；保存时会把多边形按扇形三角化。

## 致谢与许可

PclCSharp 独立维护，原作者为舒登登（booksuper），初始代码源自 [booksuper/PclCSharp](https://github.com/booksuper/PclCSharp)。

许可证为 **GPL-3.0-only**，见 [LICENSE](LICENSE)。PCL、VTK、Boost、FLANN 等第三方二进制保留各自许可证；文本随 `PclCSharp.Runtime.win-x64` 放在 `licenses/` 下，并由 `THIRD-PARTY-NOTICES.md` 索引。
