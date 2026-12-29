using System;
using System.Globalization;
using System.IO;
using PclCSharp;
using PointCloudSharp;

internal static class Program
{
    private sealed class Options
    {
        internal double PlaneDistance = 0.012;
        internal int MinimumPlaneInliers = 40;
        internal int RemainingLimit = 32;
        internal double ClusterTolerance = 0.08;
        internal int MinimumClusterSize = 8;
        internal int MaximumClusterSize = int.MaxValue;
    }

    private static int Main(string[] args)
    {
        if (args.Length < 2 || args[0] == "--help")
        {
            Console.WriteLine("Usage");
            Console.WriteLine("  PlaneClusterDemo <input.pcd|--sample> <output-directory> [options]");
            Console.WriteLine("  --plane-distance <distance>      Inlier distance (default 0.012)");
            Console.WriteLine("  --min-plane-inliers <count>      Required plane support (default 40)");
            Console.WriteLine("  --min-remaining <count>          Stop at or below this point count (default 32)");
            Console.WriteLine("  --cluster-tolerance <distance>   Euclidean neighbor distance (default 0.08)");
            Console.WriteLine("  --min-cluster-size <count>       Minimum cluster size (default 8)");
            Console.WriteLine("  --max-cluster-size <count>       Maximum cluster size (default unlimited)");
            return args.Length > 0 && args[0] == "--help" ? 0 : 2;
        }

        try
        {
            var options = ReadOptions(args);
            using var source = new PointCloudXYZ();
            if (args[0] == "--sample")
                AddSample(source);
            else if (Io.loadPcdFile(Path.GetFullPath(args[0]), source.PointCloudXYZPointer) == 0)
                throw new IOException($"Could not load '{args[0]}'.");

            using var remaining = new PointCloudXYZ();
            Filter.RemoveNonFinite(source, remaining);
            Console.WriteLine($"Loaded {source.Size} points and kept {remaining.Size} finite points.");
            RemovePlanes(remaining, options);
            SaveClusters(remaining, options, Path.GetFullPath(args[1]));
            return 0;
        }
        catch (Exception error)
        {
            Console.Error.WriteLine(error.Message);
            return 1;
        }
    }

    private static Options ReadOptions(string[] args)
    {
        var options = new Options();
        for (int i = 2; i < args.Length; i += 2)
        {
            string name = args[i];
            if (i + 1 == args.Length) throw new ArgumentException($"Missing value for {name}.");
            string value = args[i + 1];
            switch (name)
            {
                case "--plane-distance": options.PlaneDistance = ReadDistance(name, value); break;
                case "--min-plane-inliers": options.MinimumPlaneInliers = ReadCount(name, value, 3); break;
                case "--min-remaining": options.RemainingLimit = ReadCount(name, value, 0); break;
                case "--cluster-tolerance": options.ClusterTolerance = ReadDistance(name, value); break;
                case "--min-cluster-size": options.MinimumClusterSize = ReadCount(name, value, 1); break;
                case "--max-cluster-size": options.MaximumClusterSize = ReadCount(name, value, 1); break;
                default: throw new ArgumentException($"Unknown option '{name}'.");
            }
        }

        if (options.MaximumClusterSize < options.MinimumClusterSize)
            throw new ArgumentException("Maximum cluster size must be at least the minimum size.");
        return options;
    }

    private static int ReadCount(string name, string value, int minimum)
    {
        if (!int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int count) || count < minimum)
            throw new ArgumentException($"{name} must be an integer of at least {minimum}.");
        return count;
    }

    private static double ReadDistance(string name, string value)
    {
        if (!double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out double distance) ||
            !(distance > 0) || double.IsInfinity(distance))
            throw new ArgumentException($"{name} must be a finite positive distance.");
        return distance;
    }

    private static void RemovePlanes(PointCloudXYZ remaining, Options options)
    {
        int plane = 0;
        while (remaining.Size > options.RemainingLimit)
        {
            var fit = SampleConsensus.FitModel(remaining, ConsensusModel.Plane, options.PlaneDistance, maxIterations: 300);
            if (fit.Inliers.Length < options.MinimumPlaneInliers)
            {
                Console.WriteLine($"Stopped without a supported plane. {remaining.Size} points remain.");
                return;
            }

            Filter.ExtractIndices(remaining, remaining, fit.Inliers, negative: true);
            Console.WriteLine($"Plane {++plane} removed {fit.Inliers.Length} points. {remaining.Size} points remain.");
        }

        Console.WriteLine($"Stopped at the remaining-point limit. {remaining.Size} points remain.");
    }

    private static void SaveClusters(PointCloudXYZ remaining, Options options, string destination)
    {
        using var clusters = new PointIndices();
        if (remaining.Size != 0)
            Segmentation.euclideanCluster(remaining.PointCloudXYZPointer, options.ClusterTolerance,
                options.MinimumClusterSize, options.MaximumClusterSize, clusters.PointIndicesPointer);

        int clusterCount = clusters.Size;
        var paths = new string[clusterCount];
        for (int i = 0; i < clusterCount; ++i)
        {
            paths[i] = Path.Combine(destination, $"cluster-{i + 1:D3}.pcd");
            if (File.Exists(paths[i]) || Directory.Exists(paths[i]))
                throw new IOException($"The output path already exists: '{paths[i]}'.");
        }
        Directory.CreateDirectory(destination);

        using var cluster = new PointCloudXYZ();
        using var readback = new PointCloudXYZ();
        for (int i = 0; i < clusterCount; ++i)
        {
            int[] rows = clusters.GetIndices(i);
            Filter.ExtractIndices(remaining, cluster, rows);
            SaveAndCheck(cluster, readback, rows.Length, paths[i]);
            Console.WriteLine($"Verified {readback.Size} points in '{paths[i]}'.");
        }
        Console.WriteLine($"Saved {clusterCount} clusters.");
    }

    private static void SaveAndCheck(PointCloudXYZ cluster, PointCloudXYZ readback, int expectedCount, string destination)
    {
        string temporaryPath = Path.Combine(Path.GetDirectoryName(destination), $".cluster-{Guid.NewGuid():N}.pcd");
        try
        {
            Io.savePcdFile(temporaryPath, cluster.PointCloudXYZPointer, binaryMode: 1);
            readback.Clear();
            if (Io.loadPcdFile(temporaryPath, readback.PointCloudXYZPointer) == 0 || readback.Size != expectedCount)
                throw new IOException($"Could not verify {expectedCount} points for '{destination}'.");

            // Same-directory move publishes only verified files and refuses to overwrite existing files.
            File.Move(temporaryPath, destination);
        }
        finally
        {
            File.Delete(temporaryPath);
        }
    }

    private static void AddSample(PointCloudXYZ source)
    {
        AddGrid(-0.6f, -0.6f, 0, 13, 13, 1, 0.1f);
        AddGrid(-0.5f, -0.5f, 0.9f, 11, 11, 1, 0.1f);
        AddGrid(-0.45f, -0.31f, 0.23f, 3, 3, 3, 0.045f);
        AddGrid(0.32f, 0.19f, 0.42f, 4, 3, 2, 0.045f);
        source.Add(new PointXYZ(float.NaN, 0, 0));

        void AddGrid(float originX, float originY, float originZ, int width, int height, int depth, float spacing)
        {
            for (int x = 0; x < width; ++x)
            for (int y = 0; y < height; ++y)
            for (int z = 0; z < depth; ++z)
                source.Add(new PointXYZ(originX + x * spacing, originY + y * spacing, originZ + z * spacing));
        }
    }
}
