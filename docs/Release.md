# NuGet 发布流程

[`publish.yml`](../.github/workflows/publish.yml) 在推送版本 tag 时自动打包并发布两个 NuGet 包：

| 包 | 内容 |
| --- | --- |
| `PclCSharp.PointCloud` | 托管点云类型库 + `PclCSharp.Native.PointCloud.dll` |
| `PclCSharp.Algorithms` | 托管算法库 + `PclCSharp.Native.Algorithms.dll`，依赖 `PclCSharp.PointCloud` |

包内容说明见 [NuGet.md](NuGet.md)。PCL/VTK 运行时约 1.9 GB，超过 nuget.org 单包 250 MB 上限，因此不打进 NuGet 包，仍由 GitHub Release 的 `runtime-<version>-win-x64.zip` 分发。

## 一次性配置

1. **nuget.org 账号**：登录 <https://www.nuget.org/>，记下 profile 名称（不是邮箱地址）。
2. **可信发布策略**：打开 <https://www.nuget.org/account/trustedpublishing> → **Add policy**，填写：

   | 字段 | 值 |
   | --- | --- |
   | Repository Owner | `lwqwag` |
   | Repository | `PclCSharp` |
   | Workflow File | `publish.yml` |
   | Environment | `release` |

   Workflow File 只填文件名（不含路径），与仓库中的 `.github/workflows/publish.yml` 对应；Environment 必须与 workflow 里的 `environment: release` 一致。

3. **GitHub 环境**：仓库 **Settings → Environments → New environment**，名称 `release`。
   在 **Environment secrets** 中添加 `NUGET_USER`，值为 nuget.org profile 名称。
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

`publish.yml` 依次执行：原生库构建 → 原生测试 → 托管库构建 → `dotnet pack` → NuGet OIDC 登录并推送 → 创建 GitHub Release（runtime/lib/demo 三个 zip）。版本号取自 tag 去掉前缀 `v`，同时写入包和程序集版本。

重复推送同一版本时，`dotnet nuget push --skip-duplicate` 会跳过已存在的版本而不是报错，便于失败后重跑。

## 本地验证打包

先构建原生 DLL（`build.ps1` 或 CMake 构建），仓库根目录的 `bin/` 中需要有 `PclCSharp.Native.Algorithms.dll` 和 `PclCSharp.Native.PointCloud.dll`，然后：

```powershell
dotnet pack src/managed/PclCSharp.PointCloud/PclCSharp.PointCloud.csproj `
  -c Release -p:Platform=x64 -p:Version=0.1.0 -o dist/nuget

dotnet pack src/managed/PclCSharp.Algorithms/PclCSharp.csproj `
  -c Release -p:Platform=x64 -p:Version=0.1.0 -o dist/nuget
```

用 `tar -tf dist/nuget/PclCSharp.Algorithms.0.1.0.nupkg` 检查包内容应包含：

```text
NuGet.md
buildTransitive/PclCSharp.Algorithms.targets
lib/net48/PclCSharp.Algorithms.dll
lib/net8.0/PclCSharp.Algorithms.dll
runtimes/win-x64/native/PclCSharp.Native.Algorithms.dll
```

包内的 `buildTransitive/*.targets` 会在非 RID 构建（包括 .NET Framework 项目）时把原生 DLL 复制到输出目录；设置 `RuntimeIdentifier` 时由 NuGet 的 `runtimes/` 机制负责。

## 常见问题

| 现象 | 原因 / 处理 |
| --- | --- |
| `NuGet/login` 返回 403 | job 缺少 `id-token: write`，或 nuget.org 策略里的 Workflow File 与实际文件名不一致 |
| `no matching policy` | 策略的 Owner / Repository / Environment 与 workflow 不一致 |
| `already_exists` | 同版本已存在；推送命令已带 `--skip-duplicate`，重跑即可 |
| 包推送成功但缺原生 DLL | 打包前没有构建原生库；`EnsureNativeBinaryForPack` 目标会在 Release 打包时直接报错 |
| 首次策略显示 “temporarily active” | 私有仓库首次发布前策略只有 7 天有效期；本仓库为公开仓库，策略长期有效 |
