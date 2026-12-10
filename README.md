# PclCSharp

## 简介

PclCSharp 是 PCL（Point Cloud Library）点云库的 .NET 包装，主要集成了点云处理功能（Io、Filter、Segmentation、SampleConsensus 等模块）。适用于 Windows 10 x64 平台。

原项目基于 **PCL 1.8.1**。当前构建通过 CMake 查找 PCL，使用 vcpkg 时以该环境安装的版本为准。

本项目独立维护。原作者为舒登登（booksuper），初始代码源自 [booksuper/PclCSharp](https://github.com/booksuper/PclCSharp)。

## 算法接口

[点云算法与调用示例](docs/Algorithms.md)

NuGet 包说明见 [docs/NuGet.md](docs/NuGet.md)，发布流程见 [docs/Release.md](docs/Release.md)。

## 项目结构

| 路径 | 内容 |
| --- | --- |
| [PclCSharp.sln](PclCSharp.sln) | 托管库和 WPF 示例的解决方案 |
| [src/managed](src/managed) | SDK 风格的算法库和点云类型库，目标为 .NET Framework 4.8 和 .NET 8 |
| [src/native](src/native) | CMake 原生算法 DLL 和点云 DLL |
| [samples](samples) | WPF 示例和按文件格式组织的点云样本 |
| [tests/native](tests/native) | C++ 单元测试 |
| [docs](docs) | 构建说明、API 用法和参考资料 |

## 构建

在 Windows x64 上使用仓库根目录的 `build.ps1` 构建原生库和托管库。详细步骤和测试命令见[构建文档](docs/BuildWithVcpkg.md)。
