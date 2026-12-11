# 点云算法接口

面向 Windows x64 CPU 构建。示例引用 `PclCSharp.Algorithms.dll` 和 `PclCSharp.PointCloud.dll`，运行时加载同一次构建生成的 `PclCSharp.Native.Algorithms.dll`、`PclCSharp.Native.PointCloud.dll` 及其依赖。

| 模块 | API | 结果 |
| --- | --- | --- |
| 版本信息 | `PclInfo.Version`、`PclInfo.Major` / `Minor` / `Revision`、`VersionNumber` | 读取编译进原生库的 PCL 版本（`PCL_VERSION_PRETTY` 等）。 |
| 滤波 | `Filter.RemoveNonFinite`、`CropBox`、`RandomSample`、`ExtractIndices`、`ProjectOnPlane`；`Filter.VoxelDownSample` / `StatisticalOutlierRemoval` / `RadiusOutlierRemoval` / `PassThrough` / `CropBox` 的带字段重载；`Filter.BilateralFilter` | 写入调用方提供的点云；带字段重载支持 `XYZI`、`RGB`、`RGBA`、`PointNormal` 并保留字段；双边滤波仅支持 `XYZI`。 |
| 条件滤波 | `PointCondition`、`Filter.ConditionalRemoval` | 用 `FieldComparison` 和 `ConditionAnd` / `ConditionOr` 组合条件；支持 `XYZ`、`XYZI`、`RGB`、`RGBA`、`PointNormal`。 |
| 特征 | `Features.EstimateNormals`（含 `indices` 重载）、`EstimateNormalsIntegral`、`ComputeFpfh`、`ComputePfh`、`ComputeBoardReferenceFrames`、`ComputeShot352` | 法线/曲率（全量、索引子集、积分图）、FPFH（33）、PFH（125）、BOARD 参考系、SHOT（352）。 |
| 关键点 | `Keypoints.DetectIss`、`Keypoints.UniformSampling` / `UniformSamplingIndices` | ISS 关键点，或 PCL UniformSampling 的采样点云/索引。 |
| 识别 | `Correspondence`、`Recognition.GeometricConsistencyGrouping`、`Recognition.Hough3DGrouping` | 按对应关系聚类，返回 `Correspondence[][]` 和每个聚类的 4×4 变换。 |
| ISM | `Histogram153`、`IsmModel`、`IsmVoteList`、`ImplicitShapeModel.Train` / `Classify` | PCL Implicit Shape Model 训练、模型持久化、投票与峰值查询。 |
| 配准 | `Registration.IterativeClosestPoint`、`GeneralizedIterativeClosestPoint`、`NormalDistributionsTransform` | 写入配准后的源点云，返回收敛状态、适配分数和行优先的源到目标 4×4 矩阵。 |
| 分割 | `Segmentation.ExtractGroundIndices` | 使用渐进形态学滤波返回地面点的零基索引。 |
| 模型拟合 | `SampleConsensus.FitModel` | 使用 RANSAC 拟合平面、直线或球面，返回系数和内点索引。 |
| 曲面 | `Surface.MovingLeastSquares`、`ConvexHull`、`ConcaveHull` | 写入平滑后的点，或写入凸包、凹包的顶点并返回指向这些顶点的多边形索引。 |
| 变换与拼接 | `Transforms.Apply`、`PointClouds.Concatenate` | 行优先 4×4 变换；按顺序拼接两个点云，XYZ 及带字段类型重载保留各自字段。 |
| 搜索索引 | `KdTreeIndex`、`OctreeIndex`、`OctreeSearch.VoxelSearch` | 构建一次索引后复用 KNN/半径查询；`OctreeIndex` 还支持体素内搜索。 |
| 离群点 | `Filter.StatisticalOutlierRemoval`、`RadiusOutlierRemoval` | 支持 `negative`，把被剔除的点写入输出。 |
| 有序点云 | `PointCloudXYZ.Width` / `Height`（可写）、`SetSize`、`ResizeOrganized`、`IsDense`、`GetIndex` | 构造并访问 `Width × Height` 的有序点云。 |
| 带字段点云 | `PointCloudXYZI`、`PointCloudXYZRGB`、`PointCloudXYZRGBA`、`PointCloudNormal`、`PointCloudPointNormal`、`PointCloudWithRange` | 保留 intensity / RGB / RGBA / 法线 / 位置+法线 / range 的容器；`PointCloudWithRange` 支持 PCD/PLY 读写，`Narf36` 为 36 bin 特征值类型。 |
| 深度图 | `RangeImage.FromPointCloud`、`GetRanges`、`GetPoint`、`RangeImageBorderExtractor`、`NarfKeypoint`、`NarfDescriptor` | RangeImage 创建/读取，边界提取，NARF 关键点和 36 bin 描述子。 |
| PCD 字段 | `PcdFields.Load`、`Fields`、`GetFloatField` / `GetIntField`、`SetFloatField` / `SetField` / `RemoveField`、`Save` | 读取、添加、修改、删除并写回 PCD 字段，不要求固定点类型。 |
| 网格 | `PolygonMesh.Load` / `Save`、`GetVertices` / `GetPolygons`、`SetVertices` / `AddPolygon` | OBJ / PLY / STL 网格读写，支持迭代多边形并重新组装网格。 |

## 滤波、特征和配准示例

```csharp
using PclCSharp;
using PointCloudSharp;

var source = new PointCloudXYZ();
var target = new PointCloudXYZ();
if (Io.loadPcdFile("source.pcd", source.PointCloudXYZPointer) == 0 ||
    Io.loadPcdFile("target.pcd", target.PointCloudXYZPointer) == 0)
    throw new System.IO.IOException("无法加载输入点云。");

var cleanSource = new PointCloudXYZ();
var cleanTarget = new PointCloudXYZ();
Filter.RemoveNonFinite(source, cleanSource);
Filter.RemoveNonFinite(target, cleanTarget);

PointNormal[] normals = Features.EstimateNormals(cleanSource, radius: 0.05);
float[] descriptors = Features.ComputeFpfh(cleanSource, normalRadius: 0.05, featureRadius: 0.1);

var aligned = new PointCloudXYZ();
RegistrationResult match = Registration.IterativeClosestPoint(
    cleanSource, cleanTarget, aligned, maxCorrespondenceDistance: 0.1);
if (match.Converged)
    Io.savePcdFile("aligned.pcd", aligned.PointCloudXYZPointer, binaryMode: 1);
```

半径、距离、分辨率和步长均使用点坐标的单位。法线估计在邻域无法定义法线时返回 `NaN`。FPFH 要求所有点都能估计出有限法线，且特征半径大于法线估计半径。GICP 的两组点云各自至少需要 4 个点，并满足 `correspondenceNeighbors` 的邻域数量。配准的初始矩阵与返回矩阵均按行优先排列，平移分量位于索引 3、7、11。

## 带字段滤波

```csharp
using (var downsampled = new PointCloudXYZI())
{
    Filter.VoxelDownSample(intensityCloud, downsampled, leafSize: 0.05);
    downsampled.Save("downsampled.pcd");
}

using (var cropped = new PointCloudXYZRGB())
{
    Filter.CropBox(colorCloud, cropped, 0, -1, -1, 1, 1, 1);

    using (var inliers = new PointCloudXYZRGB())
        Filter.StatisticalOutlierRemoval(cropped, inliers, meanK: 20, stddevMultiplier: 1.0f);
}
```

`Filter` 为 `PointCloudXYZI`、`PointCloudXYZRGB`、`PointCloudXYZRGBA`、`PointCloudPointNormal` 提供 `VoxelDownSample`、`StatisticalOutlierRemoval`、`RadiusOutlierRemoval`、`PassThrough`、`CropBox` 重载；输出保留 intensity、颜色、法线等字段。`PassThrough` 的字段名可以是 `x` / `y` / `z`（`XYZI` 也支持 `intensity`），统计和半径滤波支持 `negative`。

`PointCloudNormal` 只包含法线分量、没有 XYZ 坐标，因此没有这些几何滤波重载；需要同时保留位置时请使用 `PointCloudPointNormal`。

`PointCloudXYZI` 还提供双边滤波：

```csharp
using (var smoothed = new PointCloudXYZI())
{
    Filter.BilateralFilter(intensityCloud, smoothed, sigmaS: 0.03, sigmaR: 0.1);
}
```

`sigmaS` 是空间高斯窗口的半尺寸，`sigmaR` 是强度标准差，二者都必须大于 0。PCL `BilateralFilter` 依赖 `intensity` 字段，因此只提供 `PointCloudXYZI` 重载。

## 条件滤波

```csharp
using (var intensity = PointCondition.Field(cloud, "intensity", ComparisonOps.GreaterThan, 10))
using (var xLimit = PointCondition.Field(cloud, "x", ComparisonOps.LessThan, 5))
using (var condition = intensity.And(xLimit))
using (var filtered = new PointCloudXYZI())
{
    Filter.ConditionalRemoval(cloud, filtered, condition, keepOrganized: false);
    filtered.Save("filtered.pcd");
}
```

`PointCondition.Field` 的字段名与 PCL 点类型注册字段一致：`XYZ` 用 `x/y/z`，`XYZI` 还可用 `intensity`，`PointNormal` 还可用 `normal_x/y/z` / `curvature`；`RGB` / `RGBA` 的 `r/g/b/a` 不是独立字段，通常只能用 `x/y/z` 或打包字段。条件的点类型必须与输入点云一致。

`ComparisonOps` 提供 `GreaterThan` / `GreaterThanOrEqual` / `LessThan` / `LessThanOrEqual` / `Equal`（对应 PCL 的 `GT/GE/LT/LE/EQ`）。PCL `ConditionalRemoval` 没有 `negative`，需要取反时请组合条件；`keepOrganized` 会保留被过滤点的位置并写入用户值。

## 特征变体

```csharp
// 只计算指定索引的法线，返回顺序与 indices 一致
PointNormal[] subsetNormals = Features.EstimateNormals(cloud, radius: 0.05, indices: new[] { 0, 10, 20 });

// PFH：每个点 125 个 bin，要求法线数量与点云一致
PointNormal[] normals = Features.EstimateNormals(cloud, radius: 0.05);
float[] pfh = Features.ComputePfh(cloud, normals, radius: 0.1);

// 积分图法线：要求有序点云（Width/Height > 1）
using (var organized = new PointCloudXYZ())
{
    Io.loadPcdFile("organized.pcd", organized.PointCloudXYZPointer);
    PointNormal[] integralNormals = Features.EstimateNormalsIntegral(
        organized, maxDepthChangeFactor: 0.02, normalSmoothingSize: 10.0, depthDependentSmoothing: true);
}
```

`EstimateNormals(cloud, radius, indices)` 只计算指定点，输出长度等于 `indices.Length`；索引越界会抛异常。

`EstimateNormalsIntegral` 使用 PCL `IntegralImageNormalEstimation`，输入必须是 `Width`/`Height` 均大于 1 的有序点云（可用 `ResizeOrganized` 构造，或从有序 PCD/PLY 加载）。按 PCL 的边界策略，边缘点可能返回 `NaN`。

`ComputePfh` 返回 `125 × 点数` 的连续数组；也提供 `PointNormal[]` 重载。PFH 要求所有点都有有限法线，且法线数量与输入点云一致。

## SHOT / BOARD 与对应关系分组

```csharp
PointNormal[] normals = Features.EstimateNormals(model, 0.05);
using (PointCloudNormal normalCloud = normals.ToPointCloudNormal())
{
    ReferenceFrame[] frames = Features.ComputeBoardReferenceFrames(model, normalCloud, 0.05);
    float[] shot = Features.ComputeShot352(model, normalCloud, 0.05); // 352 × 点数
}

var correspondences = new[]
{
    new Correspondence(queryIndex: 0, matchIndex: 10),
    new Correspondence(queryIndex: 1, matchIndex: 11),
    // ...
};

GroupingResult result = Recognition.GeometricConsistencyGrouping(
    model, scene, correspondences, gcSize: 0.01, gcThreshold: 3);
```

`ComputeShot352` 内部用 BOARD 计算局部参考系，返回 `352 × 点数` 的连续数组；`ComputeBoardReferenceFrames` 返回每个点的 9 个轴分量。SHOT 对无法定义参考系的点会输出非有限值，调用方应按需过滤。

`Correspondence` 只有 `QueryIndex`（模型索引）、`MatchIndex`（场景索引）和 `Distance`。`GeometricConsistencyGrouping` / `Hough3DGrouping` 返回 `GroupingResult`：

- `Clusters`：每个聚类的对应关系数组
- `Transformations`：每个聚类的行优先 4×4 变换

`Hough3DGrouping` 额外需要模型/场景法线，内部会计算 BOARD 参考系；对退化或对应关系不足的输入可能返回 0 个聚类。

## Implicit Shape Model

```csharp
using (var model = ImplicitShapeModel.Train(
    trainingClouds, trainingNormals, trainingClasses,
    samplingSize: 0.03, featureRadius: 0.05, numberOfClusters: 10))
{
    model.Save("model.ism");

    using (var loaded = IsmModel.Load("model.ism"))
    using (var votes = ImplicitShapeModel.Classify(loaded, scene, sceneNormals, classOfInterest: 0, featureRadius: 0.05))
    {
        Console.WriteLine(votes.VoteCount);
        IsmPeak[] peaks = votes.FindStrongestPeaks(classOfInterest: 0, radius: 0.1, sigma: 0.05);
    }
}
```

`Histogram153` 是 153 bin 的托管容器；ISM 内部使用 `pcl::FPFHEstimation<PointXYZ, Normal, Histogram<153>>` 作为特征估计器。训练数据、法线和类别必须一一对应；类别编号必须从 0 开始连续。

`IsmModel` 支持 `Save` / `Load` 及 `NumberOfClasses` / `NumberOfVisualWords` / `NumberOfClusters` / `DescriptorDimension`。`IsmVoteList` 提供 `VoteCount`、`FindStrongestPeaks` 和 `GetDensityAtPoint`。

ISM 训练对采样尺寸、特征半径和聚类数敏感。官方 ISM 示例数据的参数为：法线半径 25、采样尺寸 2.0、特征半径 30.0、聚类数使用默认值（0 表示不覆盖 PCL 默认值）；原生 CTest `ism` 用 `samples/data/pcd/ism_train_cat.pcd` / `ism_test_cat.pcd` 覆盖训练、分类和峰值查询。训练失败时 `Train` 抛 `InvalidOperationException`。该接口目前只支持 `PointCloudXYZ` + `PointCloudNormal`。

## 深度图与 RangeImage

```csharp
using (RangeImage range = RangeImage.FromPointCloud(
    cloud,
    angularResolution: 0.5 * Math.PI / 180.0,
    maxAngleWidth: Math.PI / 3.0,
    maxAngleHeight: Math.PI / 6.0))
{
    float[] ranges = range.GetRanges();       // Width * Height，行优先
    RangeImagePoint center = range.GetPoint(range.Width / 2, range.Height / 2);
}

using (var withRange = new PointCloudWithRange())
{
    withRange.Push(x: 1, y: 2, z: 3, range: 4.5);
    withRange.GetPointValues(0, out double x, out double y, out double z, out double range);
}

var narf = new Narf36(1, 2, 3, roll: 0, pitch: 0, yaw: 0, new float[36]);
```

`RangeImage` 的角度参数使用弧度；`FromPointCloud` 默认分辨率 0.5°、水平 360°、垂直 180°。`GetPoint` 越界会抛异常。

`PointCloudWithRange` 是 `pcl::PointWithRange` 容器（x/y/z/range），`Narf36` 是位置 + 姿态 + 36 bin 的值类型。

```csharp
BorderDescription[] borders = RangeImageBorderExtractor.Compute(range);
foreach (BorderDescription border in borders)
{
    if (border.HasTrait(BorderTrait.ObstacleBorder))
    {
        // border.X / border.Y / border.Traits
    }
}

int[] keypoints = NarfKeypoint.Compute(range, supportSize: 0.5, minInterest: 0.1);
Narf36[] descriptors = NarfDescriptor.Compute(range, keypoints, supportSize: 0.5);
```

`BorderDescription` 暴露 `X`、`Y`、`Traits`（PCL `BorderTraits` 32 位 bitmask）以及 `HasTrait(BorderTrait)`；`BorderTrait` 覆盖 obstacle/shadow/veil 及方向位。

`NarfKeypoint` 返回 RangeImage 的像素索引；`NarfDescriptor` 接受这些索引并返回 `Narf36[]`。对平面或退化输入，关键点可能为 0，这是正常结果。

```csharp
// 打开原生 VTK 窗口；阻塞到窗口关闭（按 q 关闭）
RangeImageVisualizer.Show(range, minValue: 0, maxValue: 10, grayscale: false, title: "Range Image");
```

`RangeImageVisualizer.Show` 依赖构建时启用的 PCL `visualization` 模块。它是独立的原生 VTK 窗口，不能直接嵌入 WPF；WPF 内嵌显示仍建议用 HelixToolkit 或导出图像。

**限制**：`RangeImage` 不提供保存/加载；`PointCloudWithRange` 已支持 PCD/PLY 读写（round-trip 保留 `range` 字段）。`PCLVisualizer` / `CloudViewer` 仍未封装。

## PCL 版本

```csharp
Console.WriteLine(PclInfo.Version);        // 例如 1.15.1
Console.WriteLine(PclInfo.VersionNumber);  // PCL_VERSION 数值
Console.WriteLine($"{PclInfo.Major}.{PclInfo.Minor}.{PclInfo.Revision}");
```

`PclInfo` 读取原生库编译时写入的 `PCL_VERSION_PRETTY` / `PCL_MAJOR_VERSION` / `PCL_MINOR_VERSION` / `PCL_REVISION_VERSION` / `PCL_VERSION`，与 NuGet 包版本无关。

## 三角网格重建

```csharp
using (var mesh = Surface.GreedyProjectionTriangulation(
    cloud, normals,
    searchRadius: 0.2,
    mu: 2.5,
    maxNearestNeighbors: 100,
    maximumSurfaceAngle: Math.PI / 4,
    minimumAngle: Math.PI / 18,
    maximumAngle: 2 * Math.PI / 3,
    normalConsistency: true))
{
    mesh.Save("mesh.ply");
}
```

`GreedyProjectionTriangulation` 要求 `normals.Size == cloud.Size`，内部把点/法线合成 `pcl::PointNormal` 后调用 PCL `GreedyProjectionTriangulation`，返回 `PolygonMesh`。默认参数与 PCL 官方 GP3 示例一致；搜索半径必须按数据尺度设置。

## 拟合系数与索引

- 平面系数为 `[a, b, c, d]`，对应 `ax + by + cz + d = 0`。
- 直线系数为 `[x, y, z, dx, dy, dz]`，包含线上一点和方向向量。
- 球面系数为 `[x, y, z, radius]`，包含球心和半径。
- `Filter.ExtractIndices` 可从原点云提取 `FitModel` 的内点或 `ExtractGroundIndices` 的地面点。
- 凸包或凹包返回的多边形使用输出顶点点云的索引。`dimension` 可以指定为 `2` 或 `3`，默认值 `0` 由 PCL 自动判定。

## 变换、拼接与搜索索引

```csharp
// 行优先 4x4，平移分量位于索引 3、7、11
var moved = new PointCloudXYZ();
Transforms.Apply(source, moved, new float[]
{
    1, 0, 0, 10,
    0, 1, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1
});

var merged = PointClouds.Concatenate(source, moved);

using (var kd = new KdTreeIndex(merged))
{
    int found = kd.NearestKSearch(x: 0, y: 0, z: 0, k: 8, out int[] indices, out float[] squaredDistances);
}

using (var octree = new OctreeIndex(merged, resolution: 0.05))
{
    int[] voxel = octree.VoxelSearch(0, 0, 0);
}
```

`KdTreeIndex` / `OctreeIndex` 在构造时复制点云并建立索引，可重复查询；销毁索引不会影响原有点云。`OctreeIndex.VoxelSearch` 返回与查询点同一体素的点索引。

`PointClouds.Concatenate` 还提供 `PointCloudXYZI`、`PointCloudXYZRGB`、`PointCloudXYZRGBA`、`PointCloudNormal`、`PointCloudPointNormal` 重载；这些重载按点类型复制，intensity、颜色、法线等字段不会丢失。

## 有序点云与离群点

```csharp
var organized = new PointCloudXYZ();
organized.ResizeOrganized(width: 640, height: 480);
organized.IsDense = true;
int index = organized.GetIndex(row: 10, column: 20);

var inliers = new PointCloudXYZ();
Filter.StatisticalOutlierRemoval(cloud, inliers, meanK: 20, stdDevMultiplier: 1.0f);

var outliers = new PointCloudXYZ();
Filter.StatisticalOutlierRemoval(cloud, outliers, meanK: 20, stdDevMultiplier: 1.0f, negative: true);
```

`Push` / `ReSize` / `Clear` 会同步维护 `Width` / `Height`：非有序点云为 `Width = Size, Height = 1`，空点为 `0/0`。需要行列结构时使用 `ResizeOrganized`，它会把点数调整为 `width × height`。

## 带字段点云与 PCD 字段

```csharp
var intensityCloud = new PointCloudXYZI();
intensityCloud.Push(x: 1, y: 2, z: 3, intensity: 42.5);
intensityCloud.Save("intensity.pcd");

var loaded = new PointCloudXYZI("intensity.pcd");
loaded.GetPointValues(0, out double x, out double y, out double z, out double intensity);

var colorCloud = new PointCloudXYZRGB();
colorCloud.Push(0, 0, 0, red: 255, green: 0, blue: 0);
colorCloud.Save("rgb.pcd");

var xyz = colorCloud.ToXyz();
var fromXyz = PointCloudXYZRGB.FromXyz(xyz);
```

`PointCloudXYZI` / `PointCloudXYZRGB` 支持 PCD 和 PLY 读写；`FromXyz` 默认把 intensity 设为 0、颜色设为白色。

```csharp
using (var rgba = new PointCloudXYZRGBA())
{
    rgba.Push(0, 0, 0, red: 255, green: 0, blue: 0, alpha: 128);
    rgba.Save("rgba.pcd");
    using (var loaded = new PointCloudXYZRGBA("rgba.pcd"))
        loaded.GetPointValues(0, out _, out _, out _, out byte r, out byte g, out byte b, out byte a);
}

PointNormal[] estimated = Features.EstimateNormals(cloud, radius: 0.05);
using (PointCloudNormal normalCloud = estimated.ToPointCloudNormal())
{
    normalCloud.Save("normals.pcd");
    PointNormal[] roundTrip = normalCloud.ToPointNormals();
}

using (PointCloudNormal normalCloud = Features.EstimateNormalCloud(cloud, radius: 0.05))
{
    normalCloud.GetPointValues(0, out double nx, out double ny, out double nz, out double curvature);
}
```

`PointCloudNormal` 包装 PCL 的 `Normal`（`normal_x`、`normal_y`、`normal_z`、`curvature`），支持 PCD/PLY 读写和 `float[]` 批量导入/导出。它的点数与配套的 XYZ 点云按索引对应；`Features.EstimateNormalCloud` / `NormalCloudExtensions` 负责在 `PointNormal[]` 与法线云之间转换。

```csharp
using (var combined = PointCloudPointNormal.FromXyzAndNormals(cloud, normalCloud))
{
    combined.GetPointValues(0, out double x, out double y, out double z,
        out double nx, out double ny, out double nz, out double curvature);
    combined.Save("point_normal.pcd");

    using (var positions = combined.ToXyz())
    using (var normals = combined.GetNormals())
    {
        // positions / normals 与 combined 按索引对应
    }
}

using (var estimated = Features.EstimatePointNormalCloud(cloud, radius: 0.05))
{
    estimated.Save("point_normal.ply");
}
```

`PointCloudPointNormal` 包装 PCL 的 `PointNormal`（位置 + 法线 + 曲率），支持 PCD/PLY 读写、与 `PointCloudXYZ` / `PointCloudNormal` 互转，以及 `ToPointNormals()` 导出法线数组。`FromXyzAndNormals` 要求两个输入点数一致。

```csharp
using (PcdFields fields = PcdFields.Load("cloud.pcd"))
{
    foreach (PcdField field in fields.Fields)
        Console.WriteLine($"{field.Name}: offset={field.Offset}, type={field.DataType}, count={field.Count}");

    float[] intensity = fields.GetFloatField("intensity");
    int[] labels = fields.GetIntField("label");
    byte[] raw = fields.GetFieldBytes("normal"); // count > 1 时按点展平

    fields.SetFloatField("label", new float[fields.PointCount]); // 添加或覆盖 Float32 字段
    fields.SetIntField("id", new int[fields.PointCount]);         // 添加或覆盖 Int32 字段
    fields.SetField("custom", new byte[fields.PointCount * 4], PcdFields.Float32, 1); // 原始字节
    fields.RemoveField("old_field");
    fields.Save("updated.pcd", binary: true);
}
```

`PcdFields` 读取字段元数据和原始字节，也可以用 `SetField` / `SetFloatField` / `SetIntField` 添加或替换字段、用 `RemoveField` 删除字段，并通过 `Save` 写回 PCD；不要求固定点类型。

`PcdFields` 仍不能直接作为滤波/算法输入，需要按字段构造 `PointCloudXYZ` 或对应的带字段容器。

## 三角网格

```csharp
using (var mesh = PolygonMesh.Load("model.stl"))
{
    PointCloudXYZ vertices = mesh.GetVertices();
    int[][] polygons = mesh.GetPolygons();
}

var output = new PolygonMesh();
output.SetVertices(vertices);
output.AddPolygon(new[] { 0, 1, 2 });
output.AddPolygon(new[] { 0, 2, 3 });
output.Save("triangle.ply");
```

`PolygonMesh` 按扩展名选择格式：`.obj`、`.ply`、`.stl`。STL 只支持三角形，保存时会把多边形按扇形三角化；读取时保留文件中的面片索引。

## 资源释放

`PointCloudXYZ`、`PointCloudXYZI`、`PointCloudXYZRGB`、`PointCloudXYZRGBA`、`PointCloudNormal`、`PointCloudPointNormal`、`PointIndices`、`KdTreeIndex`、`OctreeIndex`、`PcdFields`、`PolygonMesh` 都实现了 `IDisposable`，内部用 `SafeHandle` 管理 native 指针：

```csharp
using (var cloud = new PointCloudXYZ())
using (var mesh = PolygonMesh.Load("model.ply"))
{
    // ...
}
```

释放后继续访问 `PointCloudXYZPointer` / `PointCloudXYZIPointer` 等指针属性会抛出 `ObjectDisposedException`，不会再出现悬空指针。`KdTreeIndex` / `OctreeIndex` 构造时会复制点云，因此释放或修改原有点云不会影响索引。
