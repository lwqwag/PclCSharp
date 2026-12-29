# 点云算法接口

面向 Windows x64 CPU 构建。示例引用 `PclCSharp.Algorithms.dll` 和 `PclCSharp.PointCloud.dll`，运行时加载同一次构建生成的 `PclCSharp.Native.Algorithms.dll`、`PclCSharp.Native.PointCloud.dll` 及其依赖。

| 模块 | API | 结果 |
| --- | --- | --- |
| 版本信息 | `PclInfo.Version`、`PclInfo.Major` / `Minor` / `Revision`、`VersionNumber` | 读取编译进原生库的 PCL 版本（`PCL_VERSION_PRETTY` 等）。 |
| 滤波 | `Filter.RemoveNonFinite`、`CropBox`、`RandomSample`、`ExtractIndices`、`ProjectOnPlane`；`Filter.VoxelDownSample` / `StatisticalOutlierRemoval` / `RadiusOutlierRemoval` / `PassThrough` / `CropBox` 的带字段重载；`Filter.BilateralFilter` | 写入调用方提供的点云；带字段重载支持 `XYZI`、`RGB`、`RGBA`、`PointNormal` 并保留字段；双边滤波仅支持 `XYZI`。 |
| 条件滤波 | `PointCondition`、`Filter.ConditionalRemoval` | 用 `FieldComparison` 和 `ConditionAnd` / `ConditionOr` 组合条件；支持 `XYZ`、`XYZI`、`RGB`、`RGBA`、`PointNormal`。 |
| 特征 | `Features.EstimateNormals`（含 `indices` 重载）、`EstimateNormalsIntegral`、`ComputeFpfh`、`ComputePfh`、`ComputeBoardReferenceFrames`、`ComputeShot352` | 法线/曲率（全量、索引子集、积分图）、FPFH（33）、PFH（125）、BOARD 参考系、SHOT（352）。法线、FPFH 和 SHOT 支持[按调用选择 OpenMP](#并行特征估计)。 |
| 关键点 | `Keypoints.DetectIss`、`Keypoints.UniformSampling` / `UniformSamplingIndices` | ISS 关键点，或 PCL UniformSampling 的采样点云/索引。 |
| 识别 | `Recognition.MatchShot352`、`GeometricConsistencyGrouping`、`Hough3DGrouping`、`GlobalHypothesesVerification` | SHOT 匹配、对应关系分组、模型到场景的 4×4 变换与候选掩码。 |
| ISM | `Histogram153`、`IsmModel`、`IsmVoteList`、`ImplicitShapeModel.Train` / `Classify` | PCL Implicit Shape Model 训练、模型持久化、投票与峰值查询。 |
| 配准 | `Registration.IterativeClosestPoint`、`IterativeClosestPointNonLinear`、`GeneralizedIterativeClosestPoint`、`NormalDistributionsTransform`、`SampleConsensusPrerejective`、`PrerejectiveThenIcp`、`IncrementalRegistration` | 支持[无初值粗配准](#无初值粗配准与-icp-精配准)和[多帧增量配准](#多帧增量配准)。返回收敛状态、适配分数和行优先的 4×4 变换矩阵。 |
| 分割 | `Segmentation.ExtractGroundIndices` | 使用渐进形态学滤波返回地面点的零基索引。 |
| 模型拟合 | `SampleConsensus.FitModel`、`FitCircle`、`FitCone` | 使用 RANSAC 拟合平面、直线、球面、二维圆、三维圆，以及带法线约束的平面、圆柱和圆锥，返回系数和内点索引。 |
| 曲面 | [Surface.MovingLeastSquares](#mls-平滑与法线估计)、`ConvexHull`、`ConcaveHull`、`Surface.FitBSplineSurface`、`Surface.FitTrimmedBSplineSurface`、`Surface.FitBSplineCurve2D` | MLS 平滑可同步输出法线和曲率。凸包和凹包返回指向输出顶点的多边形索引；B 样条接口输出网格或采样曲线。 |
| 变换与拼接 | `Transforms.Apply`、`PointClouds.Concatenate` | 行优先 4×4 变换；按顺序拼接两个点云，XYZ 及带字段类型重载保留各自字段。 |
| 搜索索引 | `KdTreeIndex`、`OctreeIndex`、`OctreeSearch.VoxelSearch` | 支持全云及[子集搜索](#子集搜索)，复用索引进行 KNN 和半径查询。`OctreeIndex` 还支持体素内搜索。 |
| 帧间变化 | [OctreePointCloudChangeDetector](#八叉树变化检测) | 比较相邻 XYZ 帧，返回新增体素中的当前帧点索引。 |
| 八叉树压缩 | [OctreePointCloudEncoder、OctreePointCloudDecoder](#八叉树点云压缩) | XYZ 和 XYZRGBA 点云序列的有损压缩与恢复。 |
| 离群点 | `Filter.StatisticalOutlierRemoval`、`RadiusOutlierRemoval` | 支持 `negative`，把被剔除的点写入输出。 |
| 有序点云 | `PointCloudXYZ.Width` / `Height`（可写）、`SetSize`、`ResizeOrganized`、`IsDense`、`GetIndex` | 构造并访问 `Width × Height` 的有序点云。 |
| 带字段点云 | `PointCloudXYZI`、`PointCloudXYZRGB`、`PointCloudXYZRGBA`、`PointCloudNormal`、`PointCloudPointNormal`、`PointCloudWithRange` | 保留 intensity / RGB / RGBA / 法线 / 位置+法线 / range 的容器；`PointCloudWithRange` 支持 PCD/PLY 读写，`Narf36` 为 36 bin 特征值类型。 |
| 深度图 | `RangeImage.FromPointCloud`、`GetRanges`、`GetPoint`、`RangeImageBorderExtractor`、`NarfKeypoint`、`NarfDescriptor` | RangeImage 创建/读取，边界提取，NARF 关键点和 36 bin 描述子。 |
| PCD 字段 | `PcdFields.Load`、`Fields`、`GetFloatField` / `GetIntField`、`SetFloatField` / `SetField` / `RemoveField`、`Save`、[动态字段滤波](#动态字段滤波) | 读取、添加、修改、删除并写回 PCD 字段，不要求固定点类型。 |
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

## 并行特征估计

法线的半径搜索、索引子集和 K 近邻估计均支持 `threadCount`。FPFH 的法线估计和直方图计算使用同一个线程数。SHOT 的全量及索引子集重载可并行计算描述子，BOARD 参考系仍串行计算，结果保留输入或索引的顺序。积分图法线仍使用现有算法。

`threadCount: 1` 使用串行路径，现有重载默认使用 `1`。大于 `1` 时，上限取请求线程数、可用逻辑处理器数和待计算行数三者的最小值。每次调用单独指定线程数。`Features.IsOpenMpAvailable` 表示当前原生库是否包含 OpenMP 特征路径。编译时检测不到 OpenMP，或配置 `-DPCLCSHARP_ENABLE_OPENMP=OFF` 时，同一接口会自动退回串行。线程数须为正整数。

```csharp
using var normalCloud = Features.EstimateNormalCloud(cloud, radius: 0.03, threadCount: 4);
float[] fpfh = Features.ComputeFpfh(cloud, normalRadius: 0.03, featureRadius: 0.06, threadCount: 4);
float[] shot = Features.ComputeShot352(cloud, normalCloud, radius: 0.07, threadCount: 4);
```

从仓库根目录运行 `./tests/AlgorithmSmoke/run.ps1 -BenchmarkFeatures` 可复测 1 与 4 线程的结果。基准对同一固定点云预热后交替执行两种设置，各采样 5 次，报告耗时中位数和最大绝对数值偏差。耗时随点数、邻域和处理器而变化。[基准记录](Roadmap.md#p11--并行特征估计)

## 无初值粗配准与 ICP 精配准

给定两组有限坐标的 `PointCloudXYZ`，`Registration.SampleConsensusPrerejective` 计算 FPFH，通过特征候选和几何一致性寻找源到目标的位姿。粗配准以各自点云的质心作为法线朝向的参考点，使参考点随刚体变换移动。`PrerejectiveThenIcp` 把粗配准位姿作为原始源点云的 ICP 初值，返回可直接应用于原始源点云的最终矩阵。

以下参数用于点间距约为 0.01 的点云。两阶段各有独立的最大对应距离，所有距离都使用点云坐标的单位。

```csharp
using var aligned = new PointCloudXYZ();
RegistrationResult match = Registration.PrerejectiveThenIcp(source, target, aligned,
    normalRadius: 0.03, featureRadius: 0.065,
    maxCorrespondenceDistance: 0.02, icpMaxCorrespondenceDistance: 0.022,
    maxIterations: 5000, numberOfSamples: 3, correspondenceRandomness: 5,
    similarityThreshold: 0.9f, inlierFraction: 0.7f);
if (match.Converged)
    Io.savePcdFile("aligned.pcd", aligned.PointCloudXYZPointer, binaryMode: 1);
```

- `normalRadius` 和 `featureRadius` 应为每个点覆盖足够多的邻点，且 `featureRadius` 必须大于 `normalRadius`。源和目标点云的点数均需达到 `numberOfSamples`，目标点数还需达到 `correspondenceRandomness`。
- `similarityThreshold` 取 `[0, 1)`，控制样本多边形的边长相似度。`inlierFraction` 取 `(0, 1]`，是粗配准中对应距离合格的源点数占源点总数的最低比例。
- 无法获得有限 FPFH 特征、找不到满足内点比例的粗配准位姿，或组合调用中 ICP 未收敛时，两种入口均返回 `Converged == false`、单位矩阵和正无穷的 `FitnessScore`，调用方的 `output` 保留原内容。参数不合法时抛出异常。

## 多帧增量配准

对已有近似对齐且相互重叠的帧，`Registration.IterativeClosestPointNonLinear` 接收两组 `PointCloudPointNormal`，返回源到目标的位姿。`curvatureWeight` 控制最近邻搜索，距离平方为 `dx² + dy² + dz² + (curvatureWeight × Δcurvature)²`。`maxCorrespondenceDistance` 对应这个距离的上限，`FitnessScore` 是源点最近邻距离的平方均值。权重为 `0` 时，仅用 XYZ 搜索。非线性优化使用匹配点的 XYZ 坐标。若所有对应点的位移在浮点精度内一致，则直接用平均位移求纯平移。输出会旋转法线并保留曲率。此接口采用与 [PCL 多帧配准教程](https://pointclouds.org/documentation/tutorials/pairwise_incremental_registration.html)相同的曲率特征表示。

两个接口均要求输入至少有 6 个点，且 XYZ 和法线分量有限。正权重时，加权后的曲率也必须有限。对应点不足，或用完迭代次数仍未满足收敛条件时，双帧调用返回 `Converged == false`、单位矩阵和正无穷分数，并保留 `output`。

`IncrementalRegistration` 适合按采集顺序处理多帧。首帧的位姿是单位矩阵，分数为 `0`。之后，每次将当前帧配准到**最近一次成功的原始帧**。以列向量表示点，矩阵按下面的顺序相乘，数组仍按行优先存储。

```text
T(当前帧 → 首帧) = T(上一成功帧 → 首帧) × T(当前帧 → 上一成功帧)
p(首帧) = T(当前帧 → 首帧) × p(当前帧)
```

如传入 `initialTransform`，它应从当前帧指向上一成功帧。适配分数反映当前帧与参考帧的匹配。`AddFrame` 返回未收敛时，`Transformation` 是沿用的上一成功帧位姿，分数为正无穷。失败帧不会覆盖输出、参考帧或累计位姿。下一次调用继续使用上一成功帧。

下例按顺序读取 `xyzFrames` 中已大致对齐的 XYZ 帧，通过现有 K 近邻法线估计生成法线和曲率，再保存配准成功的帧。

```csharp
using var sequence = new IncrementalRegistration(maxCorrespondenceDistance: 0.06, curvatureWeight: 1);
using var aligned = new PointCloudPointNormal();
int acceptedFrameCount = 0;
foreach (PointCloudXYZ xyz in xyzFrames)
{
    using var normals = Features.EstimateNormalCloudKSearch(xyz, k: 20);
    using var frame = PointCloudPointNormal.FromXyzAndNormals(xyz, normals);
    RegistrationResult pose = sequence.AddFrame(frame, aligned);
    if (pose.Converged)
        aligned.Save($"frame-{acceptedFrameCount++}.pcd");
}
```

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

## 平面剥离与聚类导出

[PlaneClusterDemo](../samples/PlaneClusterDemo) 读取 XYZ PCD，剔除非有限点，然后重复拟合并移除平面。剩余点数达到 `--min-remaining` 时结束。找不到达到 `--min-plane-inliers` 的平面时也结束，并把剩余点交给欧氏聚类。

`PointIndices.GetIndices(i)` 返回第 `i` 个簇的托管索引副本，索引从零开始，指向剥离平面后的点云。每个簇写入一个二进制 PCD，并回读核对点数后再保存为 `cluster-001.pcd` 等文件。传入新的输出目录即可保留以前的结果。

```powershell
$env:PATH = "$(Resolve-Path bin);$(Resolve-Path depend/x64);$env:PATH"
dotnet run --project samples/PlaneClusterDemo -c Release -p:Platform=x64 -f net8.0 -- --sample build/plane-clusters
```

固定样例剥离两个平面，输出点数为 27 和 24 的两个簇。将 `--sample` 换成输入 PCD 路径即可处理自己的数据。`--help` 可查看平面距离、簇距离和点数阈值，也可以将 `-f net8.0` 换为 `-f net48`。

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

给定完整的 `PointCloudXYZ model` 和 `scene`，以下示例用几何一致性分组（GC）生成候选，再用 ICP 精配准和全局假设验证（GHV）筛选。也可以用 Hough 分组生成候选。示例参数对应点间距约 0.01 的场景，所有空间距离与点云坐标同单位。

```csharp
var mi = Keypoints.UniformSamplingIndices(model, 0.03);
var si = Keypoints.UniformSamplingIndices(scene, 0.03);
using var mn = Features.EstimateNormalCloudKSearch(model, 16);
using var sn = Features.EstimateNormalCloudKSearch(scene, 16);
var md = Features.ComputeShot352(model, mn, 0.065, mi, out var mf);
var sd = Features.ComputeShot352(scene, sn, 0.065, si, out var sf);
var matches = Recognition.MatchShot352(md, sd, maxSquaredDistance: 0.20);

using var mk = new PointCloudXYZ();
using var sk = new PointCloudXYZ();
Filter.ExtractIndices(model, mk, mi);
Filter.ExtractIndices(scene, sk, si);
var groups = Recognition.GeometricConsistencyGrouping(mk, sk, matches, 0.015, 5);
// 改用 Hough 时，复用 SHOT 的局部参考系。
// var groups = Recognition.Hough3DGrouping(mk, mf, sk, sf, matches, 0.025, 5);

var aligned = new List<PointCloudXYZ>();
var poses = new List<float[]>();
try
{
    foreach (var guess in groups.Transformations)
    {
        var candidate = new PointCloudXYZ();
        aligned.Add(candidate);
        var fit = Registration.IterativeClosestPoint(model, scene, candidate,
            0.025, initialTransform: guess);
        if (!fit.Converged)
        {
            aligned.RemoveAt(aligned.Count - 1);
            candidate.Dispose();
            continue;
        }
        poses.Add(fit.Transformation);
    }

    bool[] keep = Recognition.GlobalHypothesesVerification(scene, aligned);
    for (int i = 0; i < keep.Length; ++i)
        if (keep[i]) Console.WriteLine(string.Join(", ", poses[i]));
}
finally
{
    foreach (var cloud in aligned) cloud.Dispose();
}
```

- `ComputeShot352` 和 `ComputeBoardReferenceFrames` 的索引重载按传入顺序输出，在整个输入点云中搜索邻域。法线数须等于原始点数。每行 SHOT 占 352 个连续的 `float`。省略索引时仍对全部点计算。
- `MatchShot352` 为每个有效场景描述子查找最近的模型描述子，跳过全零或含 NaN、Infinity 的行。仅保留平方 L2 距离 `Distance < maxSquaredDistance` 的匹配。对匹配 `c`，原始点索引为 `mi[c.QueryIndex]` 和 `si[c.MatchIndex]`。
- GC 和 Hough 使用关键点行号。每个 `Clusters[i]` 对应一个从模型到场景、行优先的 4×4 矩阵 `Transformations[i]`。Hough 可接收上述 BOARD 参考系和投票格宽，也保留从法线计算参考系的重载。退化场景可能没有候选。
- GHV 的输入是已经变换到场景坐标系的候选点云，输出掩码与候选顺序一致。`resolution` 控制降采样，`occupancyResolution` 控制占用网格，`inlierThreshold` 和 `regularizer` 控制内点判定与离群惩罚。按点间距选择足以估计法线的 `normalRadius`。关闭 `detectClutter` 时，降采样后的场景须能在每个点估计法线。开启时可调整 `clutterRadius` 和 `clutterRegularizer`。
- 深度遮挡推理默认关闭。仅在相机坐标系、场景和候选点的 Z 都为正时启用 `useOcclusion`，用 `occlusionThreshold` 设置深度容差。无序点云由 PCL 构造深度缓冲区。

[完整测试](../tests/AlgorithmSmoke/Program.cs) 用带杂波的非对称曲面验证两种分组，另用前景挡住部分模型验证 GHV。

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

`RangeImage` 的角度参数使用弧度；`FromPointCloud` 默认分辨率 0.5°、水平 360°、垂直 180°。默认传感器位姿为单位矩阵。需要从其他视角投影时，传入行优先的刚体矩阵 `sensorPose`，将传感器坐标变换到点云坐标。`GetPoint` 的 XYZ 使用输入点云坐标系，`Range` 是点到传感器的距离。`GetPoint` 越界会抛异常。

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

快速查看 `PointCloudXYZ`、`PointCloudXYZRGB` 或 `PointCloudXYZRGBA`。PCL 的 `CloudViewer` 用 RGBA 点云的 RGB 通道着色，将各点的 `A` 一律按全不透明显示。PCL 使用自己的渲染线程，`ShowCloud` 等待当前帧提交完成。连续调用时使用相同的 ID 更新画面。以下示例中的 `cloud` 是已有的非空点云。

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

### 交互式 ICP 和连续帧

[InteractiveIcpDemo](../samples/InteractiveIcpDemo) 在 Windows x64 桌面显示三帧固定点云。绿色为上一帧，橙色为当前帧。F8 执行一次 ICP 迭代并更新误差，F9 接受当前预览并进入下一帧，F10 重置，Esc 退出。

每次迭代将当前原始帧配准到上一原始帧，并将上一次求得的相对位姿作为初值。ICP 返回的完整相对位姿已经包含初值。示例将它乘到上一帧累计位姿的右侧，并对当前原始帧应用所得矩阵一次。失败时保留预览和已接受的位姿。

```powershell
$env:PATH = "$(Resolve-Path bin);$(Resolve-Path depend/x64);$env:PATH"
dotnet run --project samples/InteractiveIcpDemo -c Release -p:Platform=x64
dotnet run --project samples/InteractiveIcpDemo -c Release -p:Platform=x64 -- --verify
```

`--verify` 在不打开窗口的情况下检查连续三帧、失败时的预览、重置和累计位姿。

### 相机视角与深度图联动

`PCLVisualizer.GetCameraPose(viewport)` 返回相机到点云坐标系的行优先 `4 × 4` 刚体矩阵。相机局部轴为 X 向右、Y 向下、Z 向前。已有多个视口时传入 `CreateViewPort` 返回的编号，读取时编号 `0` 表示第一个渲染器。

每次视角变动后，用同一份点云和新的位姿生成深度图。以下示例可在 WPF `DispatcherTimer` 的 Tick 中调用。`depthViewport` 是已加载的 `VtkView`，独立 PCL 窗口和 WPF 控件均在当前 UI 线程创建。可缓存上一次位姿，只在矩阵有变化时刷新。

```csharp
viewer.SpinOnce(1, false);
if (!viewer.WasStopped)
{
    using var depth = RangeImage.FromPointCloud(cloud, viewer.GetCameraPose(),
        angularResolution: Math.PI / 180, maxAngleWidth: Math.PI / 2, maxAngleHeight: Math.PI / 2);
    depthViewport.ShowRangeImage(depth);
}
```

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

## MLS 平滑与法线估计

`Surface.MovingLeastSquares` 根据输出点云的类型选择计算内容。传入 `PointCloudXYZ` 时只输出平滑坐标，传入 `PointCloudPointNormal` 时在同一次局部拟合中计算坐标、法线和曲率。成功调用会覆盖输出点云，输入为空时清空输出。

```csharp
// cloud 是已去除非有限坐标的 PointCloudXYZ。若坐标单位为米，搜索半径为 3 cm。
using var surface = new PointCloudPointNormal();
Surface.MovingLeastSquares(cloud, surface, radius: 0.03, polynomialOrder: 2);
if (surface.Size > 0)
{
    var point = surface[0];
    Console.WriteLine($"法线 ({point.NormalX}, {point.NormalY}, {point.NormalZ})，曲率 {point.Curvature}");
    surface.Save("smoothed.pcd");
}

// 后续算法需要两个点云时，从同一个结果拆分。
using var positions = surface.ToXyz();
using var normals = surface.GetNormals();
```

- `radius` 是与坐标同单位的有限正数。半径内少于 3 个点（含查询点）时 PCL 跳过该点，结果可能少于输入。将 `normals` 与拆出的 `positions` 配对使用。
- `polynomialOrder` 默认为 2。设为 1 时使用局部平面投影。已有的 XYZ 重载接受相同参数。
- MLS 不保证所有法线朝向一致。与已知平面比较时可取单位法向量点积的绝对值。需要统一朝向时应另行处理。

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

## B 样条曲面与曲线

该功能要求 PCL 以 `BUILD_surface_on_nurbs=ON` 构建；vcpkg 对应 feature 为 `surface-on-nurbs`（当前构建脚本和 CI 已启用）。

```csharp
using (var mesh = Surface.FitBSplineSurface(
    cloud, order: 3, refinement: 5, iterations: 10, meshResolution: 128))
{
    mesh.Save("surface.ply");
}

using (var trimmed = Surface.FitTrimmedBSplineSurface(
    cloud, order: 3, refinement: 5, iterations: 10, meshResolution: 128))
{
    trimmed.Save("trimmed.ply");
}

using (var curve = Surface.FitBSplineCurve2D(
    planarCloud,
    method: Surface.BSplineCurveMethod.Sdm,
    order: 3,
    controlPoints: 10,
    smoothness: 0.000001,
    rScale: 1.0,
    samples: 8))
{
    // 采样后的 XY 曲线，Z 为 0
}
```

- `FitBSplineSurface` 使用 `pcl::on_nurbs::FittingSurface`，先按 PCA 包围盒初始化，再执行曲面细化和最小二乘求解，最后三角化为 `PolygonMesh`。
- `FitTrimmedBSplineSurface` 在曲面拟合后按 PCL 官方 11/4 流程拟合参数域修剪曲线，并使用 `convertTrimmedSurface2PolygonMesh`。
- `FitBSplineCurve2D` 支持 `Pdm` / `Tdm` / `Sdm` / `Apdm` / `Asdm`（PCL 1.15.1 未导出 `FittingCurve2dATDM`，因此未封装 `Atdm`）；输入只使用 x/y，返回按元素采样的折线点云。
- `order` 必须在 2 以上；`refinement`、`iterations` 和 `meshResolution` 按数据尺度/精度要求设置。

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

## 八叉树点云压缩

`OctreePointCloudEncoder` 和 `OctreePointCloudDecoder` 封装 PCL 的 `OctreePointCloudCompression`，处理已有的 XYZ 或 XYZRGBA 点云。每个序列各保留一个编码器和解码器，每次调用处理一帧。

```csharp
// frames 是按采集顺序排列的 IEnumerable<PointCloudXYZ>。
using var encoder = new OctreePointCloudEncoder(OctreeCompressionProfile.Medium);
using var decoder = new OctreePointCloudDecoder();
using var restored = new PointCloudXYZ();
foreach (var cloud in frames)
{
    byte[] packet = encoder.Encode(cloud, out bool isKeyFrame);
    decoder.Decode(packet, restored);
    Console.WriteLine($"关键帧 {isKeyFrame}，{packet.Length} 字节，恢复 {restored.Size} 点");
}
```

彩色点云的输入和输出都使用 `PointCloudXYZRGBA`。三个配置采用 PCL 的在线预设，体素边长均为 0.01，长度与输入坐标同单位。

| 配置 | 坐标处理 | RGB 每通道保留位数 |
| --- | --- | --- |
| `Low` | 每个占用体素只保留一个体素中心，颜色按体素平均 | 4 |
| `Medium`（默认） | 保留点数，坐标量化步长 0.005 | 5 |
| `High` | 保留点数，坐标量化步长 0.0001 | 7 |

- 所有配置均有损，解码后点序可能改变，输出为无组织点云。Alpha 统一为 255。传感器位姿、其他 PCD 字段及原始行号不会随帧保存。
- 输入必须非空，坐标有限且每个分量的绝对值小于 `0.01 × 2^27`。大坐标场景可先统一转换到局部坐标系。
- 首帧、切换点类型后以及编码器 `Reset()` 后的首帧均为关键帧。PCL 也会周期性插入关键帧，树深增加时会提前插入。需要随机访问时请保存 `isKeyFrame` 对应的位置。
- 预测帧依赖上一帧。重置解码器后必须先解码关键帧。截断、校验失败、点类型不匹配或前帧缺失时抛出 `InvalidDataException`，输出保持原值。可补回正确帧按顺序重试，或直接从下一个关键帧恢复。
- 每个 `byte[]` 包含一帧 PCL 数据和 24 字节的 PclCSharp 封装，记录类型、版本、长度、前帧及本帧校验值。保存多帧时须保留各帧边界。接口只接收来自可信编码器的完整帧，不能直接读取原始 PCL 字节流或压缩 PCD。校验用于发现意外损坏，无法认证数据来源。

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

## 动态字段滤波

`Filter.VoxelDownSample` 和 `Filter.ExtractIndices` 直接处理 `PcdFields` 内部的 `PCLPointCloud2`。两者都返回独立的 `PcdFields`，可继续滤波、修改字段或保存。输入保持不变，结果用 `using` 释放。

```csharp
using var source = PcdFields.Load("table_scene_lms400_downsampled.pcd");
using var voxels = Filter.VoxelDownSample(source, leafSize: 0.02);
float[] intensity = voxels.GetFloatField("intensity");
int[] rows = Enumerable.Range(0, voxels.PointCount).Where(i => intensity[i] >= 10).ToArray();
using var selected = Filter.ExtractIndices(voxels, rows);
if (selected.PointCount > 0)
    selected.Save("selected.pcd", binary: true);
```

示例需引用 `System.Linq`。这里的行号属于降采样结果。提取使用零基索引，按首次出现顺序去重，逐字节复制完整点记录。`negative: true` 按输入顺序返回补集。空索引正选为空、反选为全部，越界索引抛出异常。提取不要求存在 XYZ 字段。

体素边长必须为有限正数，单位与坐标一致。网格以原点为界，负坐标按向下取整划分。结果按体素 Z、Y、X 升序排列。每个体素按下表合并。

| 字段 | 处理方式 |
| --- | --- |
| `x`、`y`、`z` | 三个字段必须都是单分量 Float32 或 Float64。跳过任一坐标非有限的点，输出剩余点的质心。 |
| 整数字段和名为 `sid`、`label`、`rgb`、`rgba` 的字段 | 按输入行序复制体素内第一个有效点的原始字节，包含浮点格式的标识和打包颜色。 |
| 其他 Float32、Float64 字段，如 `intensity`、`distance` | 逐分量对有限值取平均，某分量全部非有限时沿用首点该分量。法线分量不会自动归一化。 |

额外的浮点标识可用 `Filter.VoxelDownSample(source, 0.02, "scan_id", "channel")` 指定保留首点原值。字段名区分大小写，不存在的字段和 XYZ 坐标名会触发参数异常。

两种滤波的输出都是单行点云，保留字段顺序、类型、分量数和传感器位姿。需要精确保留字段字节时请用二进制保存。若要用本地桌面场景复核读写，可在构建原生库后运行 `./tests/AlgorithmSmoke/run.ps1 -TableScene <PCD路径>`。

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

`PointCloudXYZ`、`PointCloudXYZI`、`PointCloudXYZRGB`、`PointCloudXYZRGBA`、`PointCloudNormal`、`PointCloudPointNormal`、`PointIndices`、`KdTreeIndex`、`OctreeIndex`、`OctreePointCloudChangeDetector`、`OctreePointCloudEncoder`、`OctreePointCloudDecoder`、`PcdFields`、`PolygonMesh` 都实现了 `IDisposable`，内部用 `SafeHandle` 管理 native 指针：

```csharp
using (var cloud = new PointCloudXYZ())
using (var mesh = PolygonMesh.Load("model.ply"))
{
    // ...
}
```

释放后继续访问 `PointCloudXYZPointer` / `PointCloudXYZIPointer` 等指针属性会抛出 `ObjectDisposedException`，不会再出现悬空指针。`KdTreeIndex` / `OctreeIndex` 构造时会复制点云，因此释放或修改原有点云不会影响索引。
