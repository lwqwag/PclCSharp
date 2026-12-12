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
| 模型拟合 | `SampleConsensus.FitModel`、`FitCircle`、`FitCone` | 使用 RANSAC 拟合平面、直线、球面、二维圆、三维圆，以及带法线约束的平面、圆柱和圆锥，返回系数和内点索引。 |
| 曲面 | `Surface.MovingLeastSquares`、`ConvexHull`、`ConcaveHull` | 写入平滑后的点，或写入凸包、凹包的顶点并返回指向这些顶点的多边形索引。 |
| 变换与拼接 | `Transforms.Apply`、`PointClouds.Concatenate` | 行优先 4×4 变换；按顺序拼接两个点云，XYZ 及带字段类型重载保留各自字段。 |
| 搜索索引 | `KdTreeIndex`、`OctreeIndex`、`OctreeSearch.VoxelSearch` | 支持全云及[子集搜索](#子集搜索)，复用索引进行 KNN 和半径查询。`OctreeIndex` 还支持体素内搜索。 |
| 帧间变化 | [OctreePointCloudChangeDetector](#八叉树变化检测) | 比较相邻 XYZ 帧，返回新增体素中的当前帧点索引。 |
| 离群点 | `Filter.StatisticalOutlierRemoval`、`RadiusOutlierRemoval` | 支持 `negative`，把被剔除的点写入输出。 |
| 有序点云 | `PointCloudXYZ.Width` / `Height`（可写）、`SetSize`、`ResizeOrganized`、`IsDense`、`GetIndex` | 构造并访问 `Width × Height` 的有序点云。 |
| 带字段点云 | `PointCloudXYZI`、`PointCloudXYZRGB`、`PointCloudXYZRGBA`、`PointCloudNormal`、`PointCloudPointNormal`、`PointCloudWithRange` | 保留 intensity / RGB / RGBA / 法线 / 位置+法线 / range 的容器；`PointCloudWithRange` 支持 PCD/PLY 读写，`Narf36` 为 36 bin 特征值类型。 |
| 深度图 | `RangeImage.FromPointCloud`、`GetRanges`、`GetPoint`、`RangeImageBorderExtractor`、`NarfKeypoint`、`NarfDescriptor` | RangeImage 创建/读取，边界提取，NARF 关键点和 36 bin 描述子。 |
| PCD 字段 | `PcdFields.Load`、`Fields`、`GetFloatField` / `GetIntField`、`SetFloatField` / `SetField` / `RemoveField`、`Save` | 读取、添加、修改、删除并写回 PCD 字段，不要求固定点类型。 |
| 网格 | `PolygonMesh.Load` / `Save`、`GetVertices` / `GetPolygons`、`SetVertices` / `AddPolygon` | OBJ / PLY / STL 网格读写，支持迭代多边形并重新组装网格。 |

## 单点与批量读写

`PclCSharp.PointCloud` 中的点云容器拥有原生资源，请用 `using` 释放。单个点属于 `PointCloudSharp` 命名空间，是按值复制的 `readonly struct`。

| 点云容器 | 单点类型 | 字段 |
| --- | --- | --- |
| `PointCloudXYZ` | `PointXYZ` | X、Y、Z |
| `PointCloudXYZI` | `PointXYZI` | X、Y、Z、Intensity |
| `PointCloudXYZRGB` | `PointXYZRGB` | X、Y、Z、R、G、B |
| `PointCloudXYZRGBA` | `PointXYZRGBA` | X、Y、Z、R、G、B、A |
| `PointCloudNormal` | `Normal` | NormalX、NormalY、NormalZ、Curvature |
| `PointCloudPointNormal` | `PointXYZNormal` | X、Y、Z、NormalX、NormalY、NormalZ、Curvature |
| `PointCloudWithRange` | `PointWithRange` | X、Y、Z、Range |

颜色通道为 `byte`，其他字段为 `float`。算法包中已有的 `PclCSharp.PointNormal` 继续表示法向量与曲率，原有 API 保持不变。

```csharp
using PointCloudSharp;

using (var cloud = new PointCloudXYZ())
{
    cloud.Add(new PointXYZ(1, 2, 3));
    cloud.AddRange(new[] { new PointXYZ(4, 5, 6), new PointXYZ(7, 8, 9) });
    var first = cloud[0];
    cloud[0] = new PointXYZ(first.X, first.Y, first.Z + 1);
    PointXYZ[] snapshot = cloud.ToArray();

    // 在后续帧中复用 buffer，按返回值读取有效部分。
    var buffer = new PointXYZ[cloud.Size];
    int count = cloud.CopyTo(buffer);
}
```

- `ToArray()` 返回独立快照。原生层按字段转换 PCL 的对齐布局。带颜色的点按 R、G、B 顺序传递。
- `CopyTo` 将整云复制到目标开头，返回写入点数，尾部保留原值。容量不足时抛出 `ArgumentException`，不会部分写入。
- 索引器越界抛出 `ArgumentOutOfRangeException`。替换单点保留有序尺寸。追加非空数据后宽度变为总点数，高度变为 1。空追加保留原尺寸。
- 新接口写入含 NaN 或无穷大的点时将原生 `is_dense` 置为 false。替换单点不会扫描整云来恢复该标记。
- .NET 8 可传入 `ReadOnlySpan<T>` 和 `Span<T>`，例如 `cloud.AddRange(source.AsSpan(start, length))` 和 `cloud.CopyTo(destination.AsSpan(offset))`。传输只在调用期间使用缓冲区。请勿在复制期间并发修改点云。

在仓库根目录完成原生 Release 构建后，运行 `./tests/PointBufferSmoke/run.ps1` 检查两个框架。加上 `-Measure` 可在 .NET 8 比较百万点逐坐标读取和批量读取的耗时，并统计 RGB 单点读取的托管分配量。

## 法线与圆柱分割

在 WpfHelixDemo 的「Seg 分割」页点击「生成样例并分割圆柱」。[完整示例](../samples/WpfHelixDemo/MainWindow.Cylinder.cs) 使用固定种子的带噪数据，先按 Z 直通滤波，再在输出视图中以橙红色显示平面、蓝色显示圆柱。输出点云只保留圆柱内点，样例半径为 0.2 m。

下面假设 `filtered` 是已滤除非有限坐标、至少含 16 个点的 XYZ 点云。

```csharp
using var normals = Features.EstimateNormalCloudKSearch(filtered, k: 16);
var plane = SampleConsensus.FitModel(filtered, normals, ConsensusModel.NormalPlane,
    distanceThreshold: 0.01, maxIterations: 200, normalDistanceWeight: 0.05);
using var rest = new PointCloudXYZ();
using var restNormals = new PointCloudNormal();
Filter.ExtractIndices(filtered, rest, plane.Inliers, negative: true);
Filter.ExtractIndices(normals, restNormals, plane.Inliers, negative: true);
var cylinder = SampleConsensus.FitModel(rest, restNormals, ConsensusModel.Cylinder,
    distanceThreshold: 0.012, maxIterations: 500, normalDistanceWeight: 0.04,
    minRadius: 0.15, maxRadius: 0.25, optimizeCoefficients: true);
if (cylinder.Inliers.Length > 0)
    Console.WriteLine($"半径 {cylinder.Coefficients[6]}，内点数 {cylinder.Inliers.Length}");
```

- `EstimateNormalCloudKSearch` 返回可释放的法线点云，`EstimateNormalsKSearch` 返回 `PointNormal[]`。K 包含查询点，取值为 3 到输入点数。原有 `EstimateNormals(cloud, radius)` 仍按半径搜索。
- 两种 `ExtractIndices` 都对索引去重。正选按首次出现顺序，反选保留原顺序。拟合时每个点需要一条同序、非零、有限的法线，曲率也必须有限。退化邻域可能产生无效法线，应对两路数据同步剔除。
- 法线权重范围为 0 到 1，默认 0.1。距离阈值用于 PCL 的加权误差。半径上下限仅适用于圆柱。法线平面系数为 `[a,b,c,d]`，圆柱系数为 `[轴上一点 x,y,z, 轴方向 dx,dy,dz, 半径]`，轴向量正负等价。无解时系数和内点均为空。圆柱内点索引属于 `rest`，不能直接用于 `filtered`。

## 圆与圆锥拟合

在 WpfHelixDemo「Seg 分割」页选择「二维圆」「三维圆」或「圆锥」。[示例](../samples/WpfHelixDemo/MainWindow.RoundModels.cs)会替换输入，左侧显示含离群点的样例，右侧显示拟合内点。圆锥样例使用解析法线。实际数据可先估计法线并同步剔除无效行。

| 模型 | 系数顺序 | 说明 |
| --- | --- | --- |
| `Circle2D` | `cx, cy, r` | 在 XY 平面拟合，Z 不参与距离计算。 |
| `Circle3D` | `cx, cy, cz, r, nx, ny, nz` | 任意空间平面上的圆，法向量正负等价。 |
| `Cone` | `apexX, apexY, apexZ, axisX, axisY, axisZ, angle` | 顶点、轴向和半角。半角为轴线与母线之间的夹角，单位为弧度。 |

```csharp
var circle = SampleConsensus.FitCircle(points, ConsensusModel.Circle3D,
    distanceThreshold: 0.005, minRadius: 0.35, maxRadius: 0.45);
var cone = SampleConsensus.FitCone(points, normals, distanceThreshold: 0.005,
    normalDistanceWeight: 0.1, minOpeningAngle: Math.PI / 9, maxOpeningAngle: Math.PI / 4);
if (cone.Inliers.Length > 0)
    Console.WriteLine($"半角 {cone.Coefficients[6] * 180 / Math.PI:F2}°");
```

使用默认限制时也可调用 `FitModel(points, ConsensusModel.Circle2D, 0.005)` 或 `FitModel(points, normals, ConsensusModel.Cone, 0.005)`。半径限制为 `0 ≤ minRadius < maxRadius`，半角限制为 `0 ≤ minOpeningAngle < maxOpeningAngle ≤ π/2`。默认优化系数，可传 `optimizeCoefficients: false` 关闭。无解时系数和内点索引均为空。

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

`NarfKeypoint` 返回 RangeImage 的像素索引。`NarfDescriptor` 接受这些索引并返回 `Narf36[]`。默认启用旋转不变模式，同一个关键点可能产生多个方向的描述子，请按返回数组的实际长度遍历。平面或退化输入可能没有关键点。

```csharp
// 打开原生 VTK 窗口；阻塞到窗口关闭（按 q 关闭）
RangeImageVisualizer.Show(range, minValue: 0, maxValue: 10, grayscale: false, title: "Range Image");
```

`RangeImageVisualizer.Show(range)` 由 PCL 自动确定显示范围，也可以像上例那样指定上下限。该接口依赖构建时启用的 PCL `visualization` 模块，会打开独立的原生 VTK 窗口并阻塞到窗口关闭。WPF 内嵌显示请使用 [VtkView.ShowRangeImage](#vtkview)。

`RangeImage` 不提供保存和加载。`PointCloudWithRange` 支持 PCD/PLY 读写并保留 `range` 字段。

## PCL 可视化窗口

`PclCSharp.Algorithms` 的 `PclCSharp` 命名空间提供以下三个独立窗口，支持 .NET Framework 4.8 和 .NET 8 Windows x64。需要启用 PCL `visualization` 的原生库和可用的 OpenGL 桌面。用 `using` 在同一线程创建、操作和释放窗口。不要在 WPF UI 线程运行阻塞循环。

### CloudViewer

快速查看 `PointCloudXYZ` 或 `PointCloudXYZRGB`。PCL 使用自己的渲染线程，`ShowCloud` 等待当前帧提交完成。连续调用时使用相同的 ID 更新画面。以下示例中的 `cloud` 是已有的非空点云。

```csharp
using (var viewer = new CloudViewer("Preview"))
{
    viewer.ShowCloud(cloud);
    while (!viewer.WasStopped(10))
        System.Threading.Thread.Sleep(10);
}
```

### PCLVisualizer

用两个视口对比 XYZ 点云 `cloud` 和 `filtered`。视口坐标与 RGB 分量范围均为 0 到 1。视口编号 0 表示全部视口。不同视口的对象也要用不同的 ID。添加和更新点云会复制输入，调用结束后可以释放原始对象。

```csharp
using (var viewer = new PCLVisualizer("Before / After"))
{
    int left = viewer.CreateViewPort(0, 0, 0.5, 1);
    int right = viewer.CreateViewPort(0.5, 0, 1, 1);
    viewer.SetBackgroundColor(0.1, 0.15, 0.2, left);
    viewer.AddPointCloud(cloud, "input", left);
    viewer.AddPointCloud(filtered, "result", right);
    viewer.SetPointColor(1, 0.55, 0.1, "result", right);
    viewer.SetPointSize(3, "result", right);
    viewer.AddCoordinateSystem(0.1);
    viewer.AddText("Press F8 to reset", 10, 10, "hint", left);
    viewer.Keyboard += (key, down) => { if (down && key == "F8") viewer.ResetCamera(); };
    viewer.Mouse += (type, button, x, y) =>
    {
        if (type == ViewerMouseEvent.Press) viewer.UpdateText($"({x}, {y})", 10, 10, "hint");
    };
    viewer.ResetCamera();
    viewer.Spin();
}
```

播放连续帧时，在 `while (!viewer.WasStopped)` 循环中调用 `UpdatePointCloud(next, "result")` 和 `SpinOnce(16)`。键鼠事件在每轮原生事件处理结束后派发。带布尔返回值的添加、修改或删除操作失败时返回 `false`，例如 ID 已存在或更新目标不存在。

`AddPointCloud` 和 `UpdatePointCloud` 支持 XYZ 和 XYZRGB。`AddPointCloudNormals` 需要一一对应的 XYZ 和 `PointCloudNormal`，可用 `Features.EstimateNormalCloud` 计算法线。支持 `SetCameraPosition`、`AddLine`、`AddSphere`、`AddPlane` 和 `AddCone`。圆锥的轴向量长度决定高度，角度单位为度。

### PCLPlotter

`AddPlotData(x, y)` 接收两个等长的 `double[]`。`AddHistogramData(samples, bins)` 对原始样本分箱。`AddFeatureHistogram` 则从已分箱的特征数组中按点索引取一行，直接绘制各维的值。PFH 用 `Features.PfhBinCount`（125），FPFH 用 `Features.FpfhBinCount`（33）。所选行必须全为有限值。

```csharp
var fpfh = Features.ComputeFpfh(cloud, normalRadius: 0.03, featureRadius: 0.06);
using (var plot = new PCLPlotter("Descriptor"))
{
    plot.SetLabels("FPFH", "Bin", "Value");
    plot.AddFeatureHistogram(fpfh, Features.FpfhBinCount, index: 0);
    plot.Plot();
}
```

在已完成原生 Release 构建的 Windows 桌面运行以下测试。测试会打开并自动关闭这三种窗口，检查帧更新、键鼠事件和图表。

```powershell
$env:PATH = (Resolve-Path bin).Path + ';' + $env:PATH
dotnet run --project tests/VisualizationSmoke -c Release -p:Platform=x64
```

## VtkView

在 Windows x64 上使用默认开启可视化的原生构建。编译 `PclCSharp.sln` 后，运行 `WpfHelixDemo`，在「IO 加载」中生成合成点云，再点击「VTK 输入」或「输入深度图」。也可直接点击「打开 VTK / VTP…」加载 legacy VTK 的 `POLYDATA` 或 XML PolyData。三维视图支持左键旋转、中键平移和滚轮缩放。

在 `net8.0-windows` 工程中设置 `UseWPF=true`、`PlatformTarget=x64`，运行 `dotnet add package PclCSharp.Wpf --prerelease`。NuGet 会自动引入 Algorithms、PointCloud 和原生运行时。使用源码时，引用 `src/managed/PclCSharp.Wpf/PclCSharp.Wpf.csproj`，将同一次构建的两个原生包装 DLL 和 `depend/x64` 下的依赖复制到应用输出目录。

```xml
<Grid xmlns:pcl="clr-namespace:PclCSharp.Wpf;assembly=PclCSharp.Wpf">
    <pcl:VtkView x:Name="Viewport" RenderMode="Offscreen" />
    <TextBlock Text="点云视图" Foreground="White" IsHitTestVisible="False"
               HorizontalAlignment="Left" VerticalAlignment="Top" Margin="12" />
</Grid>
```

在控件加载后的 UI 线程调用以下方法。每次显示会替换场景并重置相机，调用结束后可以释放输入对象。

```csharp
Viewport.ShowPointCloud(cloud);
using var image = RangeImage.FromPointCloud(cloud);
Viewport.ShowRangeImage(image);  // 近处亮，远处暗，无效像素为黑色
Viewport.LoadPolyData("surface.vtp");
Viewport.ResetCamera();
Viewport.Clear();
```

| RenderMode | 适用场景 |
| --- | --- |
| `Native`（控件默认） | 通过 `HwndHost` 显示原生 OpenGL 子窗口，避免每帧像素回读。WPF 工具栏应放在视口外。 |
| `Offscreen`（示例默认） | VTK 离屏渲染后写入复用的 `WriteableBitmap`。支持 WPF 覆盖层、裁剪、透明度和 `RenderTargetBitmap` 截图。高分辨率交互时需要承担像素回读开销。 |

运行中修改 `Viewport.RenderMode` 会保留场景、图层和相机。示例中勾选「离屏渲染」，可在视口右上角开启「点选 / 框选」，单击查询点坐标，拖动统计框内点数。关闭选取模式可恢复相机操作。运行体素下采样后，点击「VTK 输入」并勾选「叠加输出点云」，即可在原始点云上查看橙色结果。

两种模式共用以下 API。主几何体的图层编号为 0，正整数编号用于附加点云。相同编号再次写入会替换该层。深度图单独显示，选点和框选适用于三维几何体。

```csharp
Viewport.ShowPointCloud(cloud);
Viewport.SetPointCloudLayer(1, filtered, System.Windows.Media.Colors.Orange);
Viewport.SetLayerVisibility(1, false);
Viewport.SetLayerVisibility(1, true);

// 坐标以控件左上角为原点，使用 WPF 逻辑单位。
var hit = Viewport.PickPoint(new System.Windows.Point(100, 80), radius: 6);
var points = Viewport.SelectPoints(new System.Windows.Rect(50, 30, 200, 120));
Viewport.RemoveLayer(1);
```

`VtkPoint` 包含 `Layer`、原始点索引 `Index` 和三维坐标 `X/Y/Z`。点选按屏幕距离取最近点，距离相同时取靠近相机的点。框选包含可见图层中投影落入框内的所有点，包括被遮挡的点。对各层分别使用索引。窗口关闭时控件自动释放。提前移除并弃用控件时，在 UI 线程调用 `Dispose()`。

### GPU 共享纹理验证

在 RTX 4060 Laptop GPU 上，独立探针通过 `WGL_NV_DX_interop` 注册 D3D9Ex 渲染目标，在 VTK 的 OpenGL 上下文中写入测试色，再由 WPF `D3DImage` 显示。探针在关闭前显式解绑并释放共享资源。此验证覆盖了单块 128×128 测试表面。控件的离屏模式仍使用 `WriteableBitmap`，将完整 VTK 帧接入共享纹理还需要处理窗口缩放、前缓冲丢失、多显卡切换和驱动兼容性。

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

## 子集搜索

给 `KdTreeIndex` 或 `OctreeIndex` 传入零基行号，只搜索选中的点。下面假设 `cloud` 至少有 10 行，所选坐标均有限。

```csharp
int[] subset = { 9, 2, 7, 2 };
using var kd = new KdTreeIndex(cloud, subset);
using var oct = new OctreeIndex(cloud, 0.05, subset);
kd.NearestKSearch(0, 0, 0, 3, out int[] rows, out float[] squaredDistances);
oct.RadiusSearch(0, 0, 0, 0.1, 10, out int[] nearby, out float[] distances);
int[] voxel = OctreeSearch.VoxelSearch(cloud, 0.05, subset, 0, 0, 0);
```

- 重复行号只计一次，坐标相同但行号不同的点分别保留。所有查询都返回原云行号，上例只可能返回 2、7、9。KNN 和半径查询的距离数组与结果逐项对应，值为平方距离。
- 空数组、空引用和越界行号均抛出参数异常。需要全云搜索时省略子集参数。索引持有点云和子集的快照，构建后可以释放源点云或修改原数组。
- 单次查询可使用 `KdTreeSearch` 和 `OctreeSearch` 的 `NearestKSearch`、`RadiusSearch` 重载。参数顺序与构造函数相同，后接查询参数。八叉树由子集建树，体素边界可能与全云建树不同。`VoxelSearch` 返回同一体素的全部行号，超出树范围时返回空数组。

## 八叉树变化检测

`previous` 和 `current` 是同一坐标系下的两帧 `PointCloudXYZ`。若坐标单位是米，下面的体素边长为 5 cm。

```csharp
using var detector = new OctreePointCloudChangeDetector(resolution: 0.05);
detector.Update(previous);
int[] indices = detector.Update(current, minPointsPerVoxel: 2);
using var added = new PointCloudXYZ();
Filter.ExtractIndices(current, added, indices);
```

- 首帧只建立基准，返回空数组。每次成功调用都会保存当前帧快照，调用后可以修改、复用或释放输入点云。空帧会把基准置空，下一帧的所有占用体素都算新增。调用 `Reset()` 后下一帧重新建立基准。
- 体素网格以原点为界。只返回上一帧为空、当前帧有点的体素中的所有点索引，按当前帧原始索引升序排列。同一体素内移动、向已有体素加点或体素消失均不报告。
- `minPointsPerVoxel` 默认 1，仅筛选本次返回结果。示例中，新增体素至少包含两个点才会返回索引，只有一个点的体素也会进入下一帧的比较基准。
- 分辨率必须为有限正数，坐标必须有限。八叉树深度上限为 30，每个坐标的绝对值须小于 `resolution × 2^29`。超出范围时可调大分辨率，或对所有帧使用同一局部坐标系。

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

`PointCloudXYZ`、`PointCloudXYZI`、`PointCloudXYZRGB`、`PointCloudXYZRGBA`、`PointCloudNormal`、`PointCloudPointNormal`、`PointIndices`、`KdTreeIndex`、`OctreeIndex`、`OctreePointCloudChangeDetector`、`PcdFields`、`PolygonMesh` 都实现了 `IDisposable`，内部用 `SafeHandle` 管理 native 指针：

```csharp
using (var cloud = new PointCloudXYZ())
using (var mesh = PolygonMesh.Load("model.ply"))
{
    // ...
}
```

释放后继续访问 `PointCloudXYZPointer` / `PointCloudXYZIPointer` 等指针属性会抛出 `ObjectDisposedException`，不会再出现悬空指针。`KdTreeIndex` / `OctreeIndex` 构造时会复制点云，因此释放或修改原有点云不会影响索引。
