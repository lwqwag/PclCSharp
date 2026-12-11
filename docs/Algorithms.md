# 点云算法接口

面向 Windows x64 CPU 构建。示例引用 `PclCSharp.Algorithms.dll` 和 `PclCSharp.PointCloud.dll`，运行时加载同一次构建生成的 `PclCSharp.Native.Algorithms.dll`、`PclCSharp.Native.PointCloud.dll` 及其依赖。

| 模块 | API | 结果 |
| --- | --- | --- |
| 滤波 | `Filter.RemoveNonFinite`、`CropBox`、`RandomSample`、`ExtractIndices`、`ProjectOnPlane` | 写入调用方提供的 `PointCloudXYZ`。`CropBox` 和 `ExtractIndices` 支持取补集。 |
| 特征 | `Features.EstimateNormals`、`ComputeFpfh` | 按输入顺序返回法线及曲率，或每点 33 个连续的 FPFH 直方图值。 |
| 关键点 | `Keypoints.DetectIss` | 写入 ISS 关键点的 XYZ 坐标。 |
| 配准 | `Registration.IterativeClosestPoint`、`GeneralizedIterativeClosestPoint`、`NormalDistributionsTransform` | 写入配准后的源点云，返回收敛状态、适配分数和行优先的源到目标 4×4 矩阵。 |
| 分割 | `Segmentation.ExtractGroundIndices` | 使用渐进形态学滤波返回地面点的零基索引。 |
| 模型拟合 | `SampleConsensus.FitModel` | 使用 RANSAC 拟合平面、直线或球面，返回系数和内点索引。 |
| 曲面 | `Surface.MovingLeastSquares`、`ConvexHull`、`ConcaveHull` | 写入平滑后的点，或写入凸包、凹包的顶点并返回指向这些顶点的多边形索引。 |
| 变换与拼接 | `Transforms.Apply`、`PointClouds.Concatenate` | 行优先 4×4 变换；把两个 XYZ 点云按顺序拼接到输出点云。 |
| 搜索索引 | `KdTreeIndex`、`OctreeIndex`、`OctreeSearch.VoxelSearch` | 构建一次索引后复用 KNN/半径查询；`OctreeIndex` 还支持体素内搜索。 |
| 离群点 | `Filter.StatisticalOutlierRemoval`、`RadiusOutlierRemoval` | 支持 `negative`，把被剔除的点写入输出。 |
| 有序点云 | `PointCloudXYZ.Width` / `Height`（可写）、`SetSize`、`ResizeOrganized`、`IsDense`、`GetIndex` | 构造并访问 `Width × Height` 的有序点云。 |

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
