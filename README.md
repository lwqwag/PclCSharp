# PclCSharp

## 简介

PclCSharp 是 PCL（Point Cloud Library）点云库的 .NET 包装，主要集成了点云处理功能（Io、Filter、Segmentation、SampleConsensus 等模块）。适用于 Windows 10 x64 平台。

原项目基于 **PCL 1.8.1**。当前构建通过 CMake 查找 PCL，使用 vcpkg 时以该环境安装的版本为准。

本项目独立维护。原作者为舒登登（booksuper），初始代码源自 [booksuper/PclCSharp](https://github.com/booksuper/PclCSharp)。

## 构建文档

- Windows x64 使用 vcpkg 构建：见 [doc/BuildWithVcpkg.md](doc/BuildWithVcpkg.md)
