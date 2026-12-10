using System;
using System.IO;
using System.Windows;

namespace WpfHelixDemo;

public partial class App : Application
{
    static App()
    {
        var rootBinPath = FindRepositoryBin();
        if (rootBinPath == null)
        {
            return;
        }

        var currentPath = Environment.GetEnvironmentVariable("PATH") ?? string.Empty;
        var hasRootBin = false;

        foreach (var entry in currentPath.Split(Path.PathSeparator, StringSplitOptions.RemoveEmptyEntries))
        {
            if (string.Equals(entry, rootBinPath, StringComparison.OrdinalIgnoreCase))
            {
                hasRootBin = true;
                break;
            }
        }

        if (!hasRootBin)
        {
            var updatedPath = string.IsNullOrEmpty(currentPath)
                ? rootBinPath
                : rootBinPath + Path.PathSeparator + currentPath;
            Environment.SetEnvironmentVariable("PATH", updatedPath);
        }
    }

    private static string? FindRepositoryBin()
    {
        for (DirectoryInfo? directory = new(AppContext.BaseDirectory); directory != null; directory = directory.Parent)
        {
            if (!File.Exists(Path.Combine(directory.FullName, "PclCSharp.sln")))
                continue;

            var bin = Path.Combine(directory.FullName, "bin");
            return Directory.Exists(bin) ? bin : null;
        }

        return null;
    }
}
