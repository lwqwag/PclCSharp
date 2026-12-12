# NuGet 发布流程

[`publish.yml`](../.github/workflows/publish.yml) 在推送版本 tag 时自动打包并发布以下四个 NuGet 包。

| 包 | 内容 |
| --- | --- |
| `PclCSharp.Runtime.win-x64` | PCL/VTK/Boost/FLANN 等 184 个运行时 DLL（约 33 MB）+ 第三方许可证声明，没有可调用的 API |
| `PclCSharp.PointCloud` | 托管点云类型库 + `PclCSharp.Native.PointCloud.dll`，依赖 `PclCSharp.Runtime.win-x64` |
| `PclCSharp.Algorithms` | 托管算法库 + `PclCSharp.Native.Algorithms.dll`，依赖 `PclCSharp.PointCloud` |
| `PclCSharp.Wpf` | .NET 8 Windows x64 的 `VtkView` 控件，依赖 `PclCSharp.Algorithms` |

包内容说明见 [NuGet.md](NuGet.md)。GitHub Release 仍然附带 `runtime/lib/demo` 三个 zip，其中 `runtime-<version>-win-x64.zip` 的 DLL 与 Runtime 包一致，并额外包含 `THIRD-PARTY-NOTICES.md` 和 `licenses/`。

## 一次性配置

1. **nuget.org 账号**：登录 <https://www.nuget.org/>，记下 profile 名称（不是邮箱地址）。
2. **可信发布策略**：打开 <https://www.nuget.org/account/trustedpublishing> → **Add policy**，填写：

   | 字段 | 值 |
   | --- | --- |
   | Repository Owner | `lwqwag` |
   | Repository | `PclCSharp` |
   | Workflow File | `publish.yml` |
   | Environment | `release` |
   | Glob Patterns and Packages | `PclCSharp*`（或分别列出上表四个包 ID，含 `PclCSharp.Wpf`） |

   Workflow File 只填文件名（不含路径）；Environment 必须与 workflow 里的 `environment: release` 一致。Glob 必须匹配实际包 ID，否则推送会返回 403 “does not have permission to access the specified package”。

3. **GitHub 环境**：仓库 **Settings → Environments → New environment**，名称 `release`。
   在 **Environment secrets** 中添加 `NUGET_USER`（必须是 Secret，不是 Variable），值为 nuget.org profile 名称。
   可选：配置 **Required reviewers**，这样每次发布都需要人工批准后才执行。

4. 首次发布成功后，在 nuget.org 的 **Manage packages** 里确认包的 Owner 正确。

> 包 ID 发布后永久存在，同名同版本不能重新上传，请先确认包名与许可证（本仓库为 `GPL-3.0-only`）。

## 发布

```powershell
# 1. 确保 main 的 CI（build.yml）通过
git push origin main

# 2. 打 tag 并推送，触发 publish.yml
git tag v0.1.0
git push origin v0.1.0
```

`publish.yml` 构建并测试原生库，构建托管库和 WPF 示例，收集运行时 DLL 与许可证，再生成 NuGet 包和发布压缩包。通过 NuGet OIDC 登录后，工作流按 **Runtime → PointCloud → Algorithms → Wpf** 的顺序推送，最后创建 GitHub Release。四个包共用去掉前缀 `v` 的标签版本号。WPF 控件使用 Algorithms 包中的原生 VTK 入口，发布时需要启用 `PCLCSHARP_ENABLE_VISUALIZATION`。

重复推送同一版本时，`dotnet nuget push --skip-duplicate` 会跳过已存在的版本而不是报错，便于失败后重跑。

## 本地验证打包

`build.ps1` 会构建原生库、收集 `depend/x64`，并生成 `depend/THIRD-PARTY-NOTICES.md` 与 `depend/licenses/`。之后：

```powershell
dotnet pack src/managed/PclCSharp.Runtime/PclCSharp.Runtime.csproj `
  -c Release -p:Platform=x64 -p:Version=0.1.0 -o dist/nuget

dotnet pack src/managed/PclCSharp.PointCloud/PclCSharp.PointCloud.csproj `
  -c Release -p:Platform=x64 -p:Version=0.1.0 -o dist/nuget

dotnet pack src/managed/PclCSharp.Algorithms/PclCSharp.csproj `
  -c Release -p:Platform=x64 -p:Version=0.1.0 -o dist/nuget

dotnet pack src/managed/PclCSharp.Wpf/PclCSharp.Wpf.csproj `
  -c Release -p:Platform=x64 -p:Version=0.1.0 -o dist/nuget
```

用 `tar -tf` 检查包内容：

```text
# PclCSharp.Algorithms.0.1.0.nupkg
NuGet.md
buildTransitive/PclCSharp.Algorithms.targets
lib/net48/PclCSharp.Algorithms.dll
lib/net8.0/PclCSharp.Algorithms.dll
runtimes/win-x64/native/PclCSharp.Native.Algorithms.dll

# PclCSharp.Wpf.0.1.0.nupkg
NuGet.md
lib/net8.0-windows7.0/PclCSharp.Wpf.dll

# PclCSharp.Runtime.win-x64.0.1.0.nupkg
NuGet.md
THIRD-PARTY-NOTICES.md
buildTransitive/PclCSharp.Runtime.win-x64.targets
lib/net48/PclCSharp.Runtime.dll
lib/net8.0/PclCSharp.Runtime.dll
runtimes/win-x64/native/*.dll          (184 个运行时 DLL)
licenses/*.txt                        (36 个第三方许可证)
```

包内的 `buildTransitive/*.targets` 会在非 RID 构建（包括 .NET Framework 项目）时把原生 DLL 复制到输出目录；设置 `RuntimeIdentifier` 时由 NuGet 的 `runtimes/` 机制负责。

## 常见问题

| 现象 | 原因 / 处理 |
| --- | --- |
| `Input required and not supplied: user` | `release` 环境没有 `NUGET_USER` secret（或加成了 Variable） |
| `NuGet/login` 返回 403 | job 缺少 `id-token: write`，或策略里的 Workflow File / Environment 不一致 |
| `no matching policy` | 策略的 Owner / Repository / Workflow / Environment 与 workflow 不一致 |
| 推送 403 `does not have permission to access the specified package` | 策略的 Glob Patterns and Packages 不包含该包（应为 `PclCSharp*`） |
| `already_exists` | 同版本已存在；推送命令已带 `--skip-duplicate`，重跑即可 |
| 包推送成功但缺原生 DLL | 打包前没有构建/收集；`EnsureNativeBinaryForPack`、`EnsureRuntimePayloadForPack` 会在 Release 打包时直接报错 |
| VTK 编译失败 `C2653: 'stdext'` | `windows-latest` 的 MSVC 14.52 移除了 `stdext::checked_array_iterator`；workflow 已固定 `windows-2022`（MSVC 14.44） |
| 首次策略显示 “temporarily active” | 私有仓库首次发布前策略只有 7 天有效期；本仓库为公开仓库，策略长期有效 |
