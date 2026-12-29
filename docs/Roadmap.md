# PclCSharp 更新计划

基线为 [1.15.1-beta.12](https://github.com/lwqwag/PclCSharp/releases/tag/v1.15.1-beta.12)，核对日期为 2026-12-12。需求来自 PclSharpDemo 的《未实现清单》，章节号沿用 [pcl-learning](https://github.com/HuangCongQing/pcl-learning)。本页跟踪实现进度，当前源码接口见[使用文档](Algorithms.md)。

清单按教程文件统计，包含 9 项未封装、4 项部分实现和 9 项缺示例。这里按可交付的功能合并重复项。优先处理已有点云类型能直接使用、可用固定数据验证、无需新增设备依赖的功能。版本号仅表示目标，后续批次按依赖排序。

**明确排除**　不开发 OpenNI / OpenNI2 设备采集、Grabber 绑定或独立适配包（03/1、03/3、08/4）。八叉树压缩只面向已有点云数据。计时使用 .NET `Stopwatch`。

## [1.15.1-beta.13](https://github.com/lwqwag/PclCSharp/releases/tag/v1.15.1-beta.13)

### P0 · 圆柱分割

教程 12/2 已实现[从法线估计到圆柱分割的完整流程](Algorithms.md#法线与圆柱分割)。[FitModel](../src/managed/PclCSharp.Algorithms/SampleConsensus.cs) 新增接收法线的重载，原有平面、直线、球面拟合用法保持不变。

- [x] **法线与索引**（10、12/2）。为法线估计增加 K 近邻参数。让 `Filter.ExtractIndices` 支持 `PointCloudNormal`，用同一组索引同步提取 XYZ 与法线。验证正选、反选的行数和顺序，拒绝越界索引及不匹配的点数。
- [x] **法线平面与圆柱**（12/1、12/2）。增加基于 `SACSegmentationFromNormals` 的拟合入口，开放法线距离权重、半径范围和系数优化开关。保留原 `FitModel` 签名、枚举值和默认行为。用带噪平面、圆柱和离群点验证剥离后的轴向、半径、内点索引及无解返回值。轴向比较允许正负反转。
- [x] **圆柱分割示例**（12/2）。在 [WPF 示例](../samples/WpfHelixDemo) 演示直通滤波、估计法线、剥离平面、拟合圆柱，分别显示平面与圆柱内点。使用固定输入，在界面显示拟合半径和内点数。

### P1 · 变化检测与回归测试

- [x] **八叉树变化检测**（03/2）。封装 [OctreePointCloudChangeDetector](Algorithms.md#八叉树变化检测)，按指定分辨率返回当前帧中新占用体素里的原始点索引。用相同两帧、同体素内移动、新增体素和连续三帧验证缓冲切换，明确首次输入及重置行为。
- [x] **NARF 托管回归测试**（10/6、16/1）。覆盖描述子数量超过关键点数时的缓冲区重试，检查每条描述子有 36 个分量。采用[测试代码](../tests/AlgorithmSmoke/Program.cs)生成的十字形深度场景，避免 CI 依赖外部演示目录。

### P2 · 圆与圆锥拟合

- [x] **[圆与圆锥拟合](Algorithms.md#圆与圆锥拟合)**（05、12）。支持二维圆、三维圆、带法线圆锥，开放半径与半角范围及系数优化选项。覆盖退化点集、无解和范围限制。[WPF 示例](../samples/WpfHelixDemo/MainWindow.RoundModels.cs)可生成三种样例并显示内点。

### P3 · 子集搜索

- [x] **[子集搜索](Algorithms.md#子集搜索)**（02、03、04）。KdTree 和 Octree 的可复用索引及静态入口支持子集。KNN、半径和体素查询返回原云行号。乱序和重复子集已与暴力搜索对照，空子集和越界索引明确报错。修复体素查询只返回第一个点的问题。

### 本地验收记录

Windows x64 Release 构建通过，33 个原生用例全部通过。WPF 示例在固定样本上得到 3,721 个平面内点、2,304 个圆柱内点，拟合半径为 0.2000 m。使用独立缓存从本地 NuGet 源安装候选版 `PclCSharp.Algorithms` 及其依赖，在 .NET Framework 4.8 和 .NET 8 上均通过[算法测试](../tests/AlgorithmSmoke)。两次测试都覆盖了 15 个关键点返回 17 个 NARF 描述子的情形。

WPF 固定样例中，二维圆和三维圆拟合半径均为 0.3999 m，各检出 128 个内点。圆锥半角为 30.00°，检出 3,072 个内点。

## [1.15.1-beta.14](https://github.com/lwqwag/PclCSharp/releases/tag/v1.15.1-beta.14)

### P4 · 动态字段滤波

- [x] **[动态字段滤波](Algorithms.md#动态字段滤波)**（09/2、09/5）。`Filter.VoxelDownSample` 和 `Filter.ExtractIndices` 直接接收并返回 `PcdFields`。索引提取按行复制原始字节。体素内连续浮点字段取均值，整数、标识和打包颜色沿用首个有效点，可指定其他保留字段。

2026-12-13 在 Windows x64 上通过 34 个原生用例及 .NET Framework 4.8、.NET 8 回归。[算法测试](../tests/AlgorithmSmoke/Program.cs)默认生成样本。另用 `table_scene_lms400_downsampled.pcd` 和 0.02 体素边长实测，41,049 点降为 11,598 点，再按索引提取两行。两份结果保存为二进制 PCD 后回读，`x y z intensity distance sid` 六个字段的类型、分量数和字节均与保存前一致。

### P5 · MLS 同步输出法线

- [x] **[MLS 平滑与法线估计](Algorithms.md#mls-平滑与法线估计)**（11/1）。`Surface.MovingLeastSquares` 新增 `PointCloudPointNormal` 输出重载，保留 XYZ 版本。每个结果点同时含平滑坐标、法线和曲率。

2026-12-13 在 Windows x64 上通过 35 个原生用例和双框架算法测试。带噪平面上两种重载的平滑坐标一致，曲率有非零值。倾斜平面样本保留 81 个点，跳过 1 个孤立点，法线与理论方向平行，曲率接近零。

### P6 · 八叉树压缩

- [x] **[八叉树点云压缩](Algorithms.md#八叉树点云压缩)**（03/1、03/3）。支持已有 XYZ、XYZRGBA 点云的有状态编解码、三档精度、自动关键帧及重置。覆盖坐标误差、颜色量化、帧间点数变化、空间范围扩大、截断、损坏、乱序及关键帧恢复。未引入设备采集。

2026-12-13 在 Windows x64 上通过 36 个原生用例和 .NET Framework 4.8、.NET 8 本地 NuGet 安装测试。用 `table_scene_lms400_downsampled.pcd` 的 41,049 个 XYZ 点验证，原始三个 Float32 分量共 492,588 字节。下表包含每帧 24 字节封装，第二帧重复第一帧输入，动态场景的压缩大小会随内容变化。

| 配置 | 关键帧（字节） | 重复帧（字节） | 恢复点数 |
| --- | ---: | ---: | ---: |
| Low | 12,685 | 1,134 | 29,389 |
| Medium | 33,517 | 21,966 | 41,049 |
| High | 119,033 | 107,482 | 41,049 |

### P7 · SHOT 匹配与候选位姿验证

- [x] **[真实 SHOT 匹配](Algorithms.md#shot--board-与对应关系分组)**（13/1）。按 `UniformSamplingIndices` 的索引顺序计算 SHOT352 和 BOARD，在完整点云中搜索邻域。`Recognition.MatchShot352` 跳过无效描述子，按平方距离筛选，返回模型和场景关键点行号。Hough 可复用同一批 BOARD 参考系。
- [x] **候选位姿验证**（13/3）。`Recognition.GlobalHypothesesVerification` 接收 ICP 对齐后的点云，支持内点、法线、遮挡、杂波及占用网格参数，按候选顺序返回布尔掩码。

2026-12-13 在 Windows x64 上通过 38 个原生用例、.NET Framework 4.8 与 .NET 8 回归及本地 NuGet 安装测试。[识别测试](../tests/AlgorithmSmoke/Program.cs) 在 957 点模型与另含 132 个杂波点的场景中得到 188 对匹配。GC 和 Hough 各输出一个候选，均通过位姿误差检查。已知变换只用于生成场景和评分。GHV 保留了 ICP 精配准结果和前景部分遮挡下的正确候选，拒绝了偏移候选。

本机 PCL 1.15.1 的 GHV 会跳过有效模型法线，遮挡计算只初始化部分深度缓冲区。[原生构建脚本](../src/native/algorithms/CMakeLists.txt) 匹配到对应源码时在构建目录生成修正版头文件，仅用于候选验证，保留系统安装原样。

### P8 · B 样条曲面与曲线

- [x] **[B 样条曲面与曲线](Algorithms.md#b-样条曲面与曲线)**（11/4、11/5）。`Surface.FitBSplineSurface` / `FitTrimmedBSplineSurface` 返回 `PolygonMesh`，`FitBSplineCurve2D` 返回采样曲线点云，支持 `Pdm` / `Tdm` / `Sdm` / `Apdm` / `Asdm`。PCL 1.15.1 未导出 `FittingCurve2dATDM`，未封装 `Atdm`。
- 构建脚本和 CI 改为安装 `pcl[visualization,surface-on-nurbs]`，缓存键同步更新。新增原生 CTest `bspline`；本地使用 PCL 源码构建的 `pcl_surface` 直接调用验证：曲面 8,192 三角面、修剪曲面 5,352 三角面、曲线 64 个采样点。

### P9 · 无初值粗配准

- [x] **[无初值粗配准与 ICP 精配准](Algorithms.md#无初值粗配准与-icp-精配准)**（14/5）。`SampleConsensusPrerejective` 复用 FPFH，开放采样数、特征候选数、相似度、对应距离和最低内点比例。`PrerejectiveThenIcp` 将粗配准位姿作为 ICP 初值。

Windows x64 Release 下 40 个原生用例全部通过，[新增用例](../tests/native/cloud_tests.cpp)覆盖 90° 旋转和大平移。[托管测试](../tests/AlgorithmSmoke/Program.cs)在 .NET Framework 4.8 和 .NET 8 上都通过了带杂波和噪声的 120° 旋转用例。精配准后的旋转误差约为 `4.40e-6 rad`，平移误差约为 `6.16e-6`，对应点 RMS 约为 `1.41e-4`。平移误差和 RMS 使用点云坐标单位。低重叠和 ICP 未收敛时返回失败并保留原输出点云。

### P10 · 多帧增量配准

- [x] **[多帧增量配准](Algorithms.md#多帧增量配准)**（14/2）。`IterativeClosestPointNonLinear` 支持 XYZ 与加权曲率的对应点搜索。`IncrementalRegistration` 将当前帧配准到上一成功帧，再按 `T(上一成功帧 → 首帧) × T(当前帧 → 上一成功帧)` 累计位姿。
- [原生测试](../tests/native/cloud_tests.cpp)和[托管测试](../tests/AlgorithmSmoke/Program.cs)覆盖曲率权重改变匹配结果、两帧位姿精度、三帧累计和失败后恢复。被拒绝的帧保留原输出、参考帧和累计位姿。

Windows x64 Release 下 42 个原生用例全部通过，.NET Framework 4.8 和 .NET 8 托管回归均通过。固定样本中，两帧配准的逐点 RMS 约为 `8.53e-6`，三帧累计到首帧后的逐点 RMS 约为 `9.40e-6`，均以点云坐标为单位。

### P11 · 并行特征估计

- [x] **[并行特征估计](Algorithms.md#并行特征估计)**（13/1、14/5）。法线、FPFH 和 SHOT 可按调用设置线程数，缺少 OpenMP 时回退到串行。[原生测试](../tests/native/cloud_tests.cpp)覆盖 1、2、4 线程、索引顺序和无效输出行。[托管测试与基准](../tests/AlgorithmSmoke/ParallelFeatures.cs)比较数值与耗时。

启用 OpenMP 和无法发现 OpenMP 的 Windows x64 Release 构建均通过全部 43 项原生测试与 .NET Framework 4.8、.NET 8 托管回归。回退构建中，请求多线程的结果与串行完全一致。

Windows x64 Release，Intel Core i9-13900HX，.NET 8.0.34。基准生成 `33 × 29` 和 `120 × 120` 的固定曲面点云，法线、FPFH 特征和 SHOT 的半径分别为 `0.03`、`0.06` 和 `0.07`。每种设置预热后交替采样 5 次，表中为耗时中位数。两种点云的法线分量和描述子各分箱最大绝对偏差均为 `0`。FPFH 耗时包含法线估计，SHOT 耗时包含 BOARD 参考系计算，使用同一份预先算好的法线云。

| 固定样本 | 算法 | 1 线程 | 4 线程 | 加速比 |
| --- | --- | ---: | ---: | ---: |
| 957 点 | 法线 | 4.07 ms | 2.97 ms | 1.37× |
| 957 点 | FPFH | 43.52 ms | 16.14 ms | 2.70× |
| 957 点 | SHOT | 52.53 ms | 41.49 ms | 1.27× |
| 14,400 点 | 法线 | 54.44 ms | 33.83 ms | 1.61× |
| 14,400 点 | FPFH | 751.81 ms | 229.07 ms | 3.28× |
| 14,400 点 | SHOT | 709.42 ms | 328.77 ms | 2.16× |

加速随点数、邻域和算法而变化。默认使用单线程以保持调用的 CPU 开销可预期，需要并行时按调用传入 `threadCount`。

## 已实现，待发布

### 可视化与示例

- [x] **[交互式 ICP 和连续帧](Algorithms.md#交互式-icp-和连续帧)**（14/3、15）。示例支持按键执行单次迭代、推进帧、重置及关闭窗口。Windows x64 原生 CTest 和三帧示例验证累计变换只应用一次，桌面验证覆盖按键和窗口关闭。
- [x] **[彩色点云与视角联动](Algorithms.md#相机视角与深度图联动)**（15/1、15/2）。`CloudViewer` 支持以不透明 RGB 显示 XYZRGBA。`PCLVisualizer.GetCameraPose` 返回可传给 `RangeImage.FromPointCloud` 的传感器位姿。Windows x64 原生和双框架托管测试验证了旋转和平移，桌面测试中相机移动后固定几何体的测距从 15 更新为 10。
- [x] **[端到端示例](Algorithms.md#平面剥离与聚类导出)**（09/5、12/3）。示例循环剥离平面，按剩余点数或有效内点判断停止。欧氏聚类后逐簇保存二进制 PCD 并回读核对点数。固定样例移除 169 点和 121 点的两个平面，剩余点云的两个簇分别回读出 27 点和 24 点。.NET Framework 4.8 和 .NET 8 均验证了两种停止条件。

Windows x64 Release 解决方案构建成功，45 项原生 CTest、双框架托管回归和桌面可视化测试通过。交互式示例的第二帧和第三帧累计配准 RMS 分别约为 `1.53e-7` 和 `3.49e-7`，以点云坐标为单位。

## 暂缓和已有覆盖

| 清单条目 | 处理决定 |
| --- | --- |
| SAC-IA（14/5） | 按独立配准算法评估。 |
| 跟踪（07）、SIFT、Harris | 跟踪章节只有外部项目链接，两个关键点算法也没有对应的教程用例。待明确输入、预期结果与数据集后再排期。 |
| 第 15 章的 WPF 集成 | 库内已有 [VtkView 点云与深度图示例](Algorithms.md#vtkview)及[独立窗口测试](../tests/VisualizationSmoke)。PclSharpDemo 接入控件属于该演示仓库的工作。原生渲染线程回调暂缓，先明确线程归属与释放规则。 |
| ISM、边界特征、贪婪三角化 | 当前版本已有相应接口和[原生测试](../tests/native/cloud_tests.cpp)，不重复排期。 |

**NARF 复核记录**　使用已发布的 `1.15.1-beta.12`、`table_scene_mug_stereo_textured.pcd`、角分辨率 0.5° 和 `minInterest=0.1`，本机在 `supportSize` 为 0.2、0.3、0.5 时分别得到 32/35、22/22、17/18 个关键点/描述子。三个调用均成功。[当前实现](../src/managed/PclCSharp.Algorithms/RangeImage.cs) 已支持扩容重试。以上数量用于复核，不作为跨环境固定断言。

## 完成条件

算法项完成后勾选对应条目，同时补齐原生回归测试、托管调用示例和[接口文档](Algorithms.md)。新增公开接口保留现有重载，验证 Windows x64 的 .NET Framework 4.8 和 .NET 8 调用。WPF 项使用 .NET 8 桌面验证。发布前从本地 NuGet 源安装候选包，检查原生入口和依赖是否随包可用。
