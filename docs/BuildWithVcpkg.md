# PclCSharp 构建方法（vcpkg）

本文档说明如何在 Windows x64 环境下，使用 vcpkg 构建 PclCSharp。

## 1. 前置条件

1. 操作系统：Windows x64
2. 安装 Visual Studio 2022（或 Build Tools），并包含 C++ 工具链
3. 安装 CMake（建议 3.20+）
4. 安装 Ninja（脚本会尝试自动安装）
5. 安装 Git（用于自动拉取 vcpkg）
6. 安装 .NET 8 SDK 或更高版本，用于构建托管库和 WPF 示例

## 2. 脚本入口

根目录脚本：`build.ps1`

该脚本现在使用 vcpkg 管理依赖，不再下载 PCL AllInOne installer。

## 3. 快速开始

在仓库根目录执行：

```powershell
.\build.ps1
```

默认行为：

1. 激活 MSVC x64 环境
2. 自动解析或拉取 vcpkg（优先参数、环境变量和常见路径）
3. 执行 `vcpkg install "pcl[visualization,surface-on-nurbs]" --triplet x64-windows`
4. 使用 vcpkg toolchain 执行 CMake configure/build
5. 执行 `dotnet build` 构建 `src/managed` 中的 SDK 风格托管库
6. 收集运行时 DLL 到 `depend\x64`（只收集 PCL/VTK 等白名单和 applocal 依赖，并清理旧 DLL），同时生成 `depend\THIRD-PARTY-NOTICES.md` 和 `depend\licenses`

从仓库根目录运行 `dotnet build PclCSharp.sln -c Release` 可构建托管库和 WPF 示例。运行示例前，先通过 `build.ps1` 构建原生 DLL。仓库中的示例从祖先目录定位 `PclCSharp.sln`，并使用同级 `bin` 查找原生 DLL。

## 4. 常用参数

### 指定 vcpkg 根目录

```powershell
.\build.ps1 -VcpkgRoot D:\pkg
```

### 指定 triplet

```powershell
.\build.ps1 -VcpkgTriplet x64-windows
```

### 只安装 Release 依赖（CI 使用的 triplet）

CI 使用自定义 triplet `x64-windows-release`（定义在 `tools/vcpkg/triplets/x64-windows-release.cmake`），只编译依赖的 Release 版本，跳过 Debug。VTK 的 Debug 构建既慢又在 GitHub runner 上不稳定，因此 CI 不再构建它。

PCL 的 `visualization` feature 会启用 `pcl_visualization` 和 VTK OpenGL/Rendering 模块，供 `PCLVisualizer`、`CloudViewer`、`PCLPlotter`、`RangeImageVisualizer` 及 WPF `VtkView` 使用。它显著增加 VTK 构建时间和运行时 DLL 体积。`surface-on-nurbs` 会额外启用 OpenNURBS 和 `pcl::on_nurbs`。CI 缓存键包含 `pcl-visualization-nurbs`，避免复用不含这些 feature 的旧缓存。

本地没有安装 `pcl_visualization` 时，可以显式关闭该层：

```powershell
.uild.ps1 -NoVisualization
```

本地也可以使用同一套依赖：

```powershell
.\build.ps1 -VcpkgTriplet x64-windows-release
```

`build.ps1` 会自动把 `tools\vcpkg\triplets` 作为 `--overlay-triplets` 传给 vcpkg，无需额外参数。默认仍是 `x64-windows`（同时安装 Release 和 Debug），适合需要调试原生层的场景。

### 指定 CMake 二进制目录

```powershell
.\build.ps1 -BuildDir build-ninja
```

说明：如果指定目录里已有非 Ninja 的 CMake 缓存（例如 Visual Studio 生成器），脚本会自动切换到 `build-ninja`，避免出现生成器不匹配错误。

### 跳过依赖安装（已安装过时）

```powershell
.\build.ps1 -SkipInstallDeps
```

### 只构建 C++ 层

```powershell
.\build.ps1 -SkipDotNet -SkipCollect
```

### 跳过 C++ 或 .NET 构建

```powershell
.\build.ps1 -SkipCpp
.\build.ps1 -SkipDotNet
```

## 5. 输出位置

1. 原生 DLL 和 Release 的 .NET Framework 4.8 DLL 输出到根目录 `bin`。
2. .NET 8 DLL 按目标框架输出到各托管工程的 `bin`。WPF 示例通过项目引用使用这一目标。
3. 运行时依赖收集到 `depend\x64`。收集逻辑由 `tools/ci/collect-runtime-dlls.ps1` 统一实现，本地和 CI 共用：只拷贝 PCL/VTK/Boost 等白名单 DLL 和当前 vcpkg 树中仍存在的 applocal 依赖，因此不会把共享 vcpkg 里的其他包（OpenCV、PyTorch 等）或旧构建残留的 debug DLL 带进发布包。

| 文件 | 用途 |
| --- | --- |
| `PclCSharp.Algorithms.dll` | C# 算法接口和点云文件读写接口 |
| `PclCSharp.PointCloud.dll` | C# 点云、点索引类型和原生对象的生命周期管理 |
| `PclCSharp.Native.Algorithms.dll` | PCL 算法与文件读写的 C++ 实现 |
| `PclCSharp.Native.PointCloud.dll` | 点云、点索引的原生存储和操作 |

C# 项目引用前两个程序集，部署时在程序目录放置两份原生 DLL 及其运行时依赖。从旧版本迁移时，更新程序集引用并重新编译调用方。

## 6. 脚本内部使用的关键 CMake 参数

构建脚本会传入以下参数：

```text
-G Ninja
-DCMAKE_BUILD_TYPE=<Config>
-DCMAKE_TOOLCHAIN_FILE=<VCPKG_ROOT>/scripts/buildsystems/vcpkg.cmake
-DVCPKG_TARGET_TRIPLET=<VcpkgTriplet>
-DVCPKG_APPLOCAL_DEPS=ON
```

## 7. 常见问题

### 1) 找不到 MSVC 工具链

请确认安装了 Visual Studio C++ 工作负载，或在 Developer PowerShell 中运行脚本。

### 2) vcpkg 自动拉取失败

检查 Git 是否可用，并确认网络可访问 `https://github.com/microsoft/vcpkg`。

### 3) Ninja 不可用

脚本会尝试通过 winget 安装；若失败请手动安装 Ninja。

### 4) 运行时缺少 DLL

先确认构建成功，再检查 `depend\x64` 是否生成并包含依赖 DLL。

### 5) GitHub Actions 下载 gl2ps 超时

构建和发布流程会在安装依赖前尝试通过 MacPorts 和 Gentoo 镜像下载 `gl2ps-1.4.2.tgz`。vcpkg 按固定 port 中的 SHA512 校验压缩包，并将校验后的文件保存到下载缓存。两个镜像均失败时，安装步骤仍会尝试已有缓存和原始下载地址。

## 8. 打包发布

构建完成后可使用 `pack.ps1` 输出 runtime/lib/demo 三个 zip。`lib` 包提供 .NET Framework 4.8 托管 DLL。打包完整示例前，可先发布 `samples/WpfHelixDemo/WpfHelixDemo.csproj` 到 `samples/WpfHelixDemo/publish`，demo 包会保留发布输出中的 .NET 8 托管 DLL，并加入原生 DLL 和运行时依赖。

## 9. C++ 单元测试

CMake 默认构建原生单元测试。测试直接链接 `PclCSharp.Native.Algorithms.dll` 对应的 CMake 目标，使用合成点云检查算法结果、配准收敛和异常输入。

```powershell
ctest --test-dir build -C Release --output-on-failure -L native
```

如果构建时指定了 `-BuildDir`，将命令中的 `build` 换成实际构建目录。仅构建库时可传入 `-DBUILD_TESTING=OFF` 配置 CMake。
