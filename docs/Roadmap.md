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

## 后续批次

### 点云处理与搜索
- [ ] **动态字段滤波**（09/2、09/5）。复用 [PcdFields 已持有的 PCLPointCloud2](../src/native/algorithms/cloud_pcd_fields.cpp)，先提供体素下采样和索引提取。用含 `intensity`、`distance`、`sid` 的 PCD 验证保存再读。提取时逐字节保留字段，体素合并时明确浮点与离散标识字段的处理规则，不能静默丢字段。
- [ ] **MLS 同步输出法线**（11/1）。给 `Surface.MovingLeastSquares` 增加 `PointCloudPointNormal` 输出重载，保留 XYZ 版本。用平面样本核对输出坐标、法线方向和曲率。
- [ ] **八叉树压缩**（03/1、03/3 合并）。独立于相机采集，先用录制或合成的 XYZ、XYZRGBA 多帧输入，提供带状态的编码、解码和重置。按压缩配置验证几何误差、颜色、关键帧恢复和截断数据处理，单独说明有损字段。

### 特征、识别与配准

- [ ] **真实 SHOT 匹配**（13/1）。复用 `UniformSamplingIndices`，让 SHOT352 和 BOARD 在关键点上计算、在完整点云上搜索邻域。增加描述子最近邻匹配，过滤无效描述子，明确平方距离阈值及模型、场景索引方向。用带杂波的已知位姿场景验证 Hough/GC，真值仅用于评分。
- [ ] **候选位姿验证**（13/3，接续 SHOT 匹配）。在 ICP 精配准后调用 `GlobalHypothesesVerification`，开放内点、遮挡和杂波参数。返回与候选顺序一致的布尔掩码，验证正确、错误及部分遮挡的候选。
- [ ] **无初值粗配准**（14/5）。优先封装 `SampleConsensusPrerejective`，复用 FPFH，开放采样数、候选近邻数、相似度、对应距离和内点比例。用大初始偏差验证粗配准接 ICP 的位姿误差，并覆盖低重叠失败。SAC-IA 单独评估，不合并两种算法的参数。
- [ ] **多帧增量配准**（14/2）。增加 `IterativeClosestPointNonLinear` 和曲率权重，先验证两帧配准，再验证至少三帧累计到首帧坐标系。记录变换方向、乘法顺序和失败帧处理，失败不更新累计位姿。
- [ ] **并行特征估计**（13/1、14/5）。为法线、FPFH、SHOT 提供可选 OpenMP 路径。验证线程数设置、无 OpenMP 时的行为和与串行结果的数值偏差，记录固定数据集耗时后再决定默认值。

### 可视化与示例

- [ ] **交互式 ICP 和连续帧**（14/3、15）。用已有的 [Keyboard、SpinOnce 和 UpdatePointCloud](../src/managed/PclCSharp.Algorithms/PCLVisualizer.cs) 配合 [ICP](../src/managed/PclCSharp.Algorithms/Registration.cs) 的单次迭代和初始变换，演示按键推进、重置、更新文字及关闭窗口。验证累计变换不会重复应用。
- [ ] **彩色点云与视角联动**（15/1、15/2）。为 `CloudViewer` 增加 XYZRGBA 输入，注明透明度处理方式。给 `PCLVisualizer` 增加相机位姿读取，给 `RangeImage.FromPointCloud` 增加传感器位姿重载。用固定几何体验证视角改变后深度图同步更新。
- [ ] **端到端示例**（09/5、12/3）。组合已有拟合、提取、聚类和 PCD 写入接口，演示循环移除平面并逐簇保存。设定剩余点数和无有效内点两种停止条件，回读验证各簇点数。

## 暂缓和已有覆盖

| 清单条目 | 处理决定 |
| --- | --- |
| B 样条曲面与曲线（11/4、11/5） | 当前构建关闭 `BUILD_surface_on_nurbs`。先验证 Windows x64 构建、依赖分发和最小拟合样例，再决定是否作为可选组件。 |
| 跟踪（07）、SIFT、Harris | 跟踪章节只有外部项目链接，两个关键点算法也没有对应的教程用例。待明确输入、预期结果与数据集后再排期。 |
| 第 15 章的 WPF 集成 | 库内已有 [VtkView 点云与深度图示例](Algorithms.md#vtkview)及[独立窗口测试](../tests/VisualizationSmoke)。PclSharpDemo 接入控件属于该演示仓库的工作。原生渲染线程回调暂缓，先明确线程归属与释放规则。 |
| ISM、边界特征、贪婪三角化 | 当前版本已有相应接口和[原生测试](../tests/native/cloud_tests.cpp)，不重复排期。 |

**NARF 复核记录**　使用已发布的 `1.15.1-beta.12`、`table_scene_mug_stereo_textured.pcd`、角分辨率 0.5° 和 `minInterest=0.1`，本机在 `supportSize` 为 0.2、0.3、0.5 时分别得到 32/35、22/22、17/18 个关键点/描述子。三个调用均成功。[当前实现](../src/managed/PclCSharp.Algorithms/RangeImage.cs) 已支持扩容重试。以上数量用于复核，不作为跨环境固定断言。

## 完成条件

算法项完成后勾选对应条目，同时补齐原生回归测试、托管调用示例和[接口文档](Algorithms.md)。新增公开接口保留现有重载，验证 Windows x64 的 .NET Framework 4.8 和 .NET 8 调用。WPF 项使用 .NET 8 桌面验证。发布前从本地 NuGet 源安装候选包，检查原生入口和依赖是否随包可用。
