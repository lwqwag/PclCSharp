using System;
using System.Diagnostics;
using PclCSharp;
using PointCloudSharp;

internal static partial class Program
{
    private const double NormalRadius = .03;
    private const double FpfhRadius = .06;
    private const double ShotRadius = .07;
    private const int ParallelFeatureThreads = 4;

    private static void TestParallelFeatures()
    {
        using var cloud = CreateFeatureRelief(33, 29);
        bool hasOpenMp = Features.IsOpenMpAvailable;
        double normalTolerance = hasOpenMp ? 1e-5 : 0;
        double fpfhTolerance = hasOpenMp ? 1e-4 : 0;
        double shotTolerance = hasOpenMp ? 1e-5 : 0;

        var normals = Features.EstimateNormals(cloud, NormalRadius, threadCount: 1);
        var parallelNormals = Features.EstimateNormals(cloud, NormalRadius, threadCount: ParallelFeatureThreads);
        Require(normals.Length == cloud.Size, "Normals must have one row per source point");
        CheckNormals(normals, Features.EstimateNormals(cloud, NormalRadius), 0, "Default normals");
        double normalError = CheckNormals(normals, parallelNormals, normalTolerance, "Radius normals");

        int[] indices = { 471, 316, 660, 316 };
        var subsetNormals = Features.EstimateNormals(cloud, NormalRadius, indices, threadCount: ParallelFeatureThreads);
        var expectedSubsetNormals = Array.ConvertAll(indices, index => normals[index]);
        CheckNormals(expectedSubsetNormals, subsetNormals, normalTolerance, "Indexed normals");
        CheckNormals(Features.EstimateNormalsKSearch(cloud, 16),
            Features.EstimateNormalsKSearch(cloud, 16, threadCount: ParallelFeatureThreads), normalTolerance, "K-nearest normals");

        var fpfh = Features.ComputeFpfh(cloud, NormalRadius, FpfhRadius, threadCount: 1);
        var parallelFpfh = Features.ComputeFpfh(cloud, NormalRadius, FpfhRadius, threadCount: ParallelFeatureThreads);
        Require(fpfh.Length == cloud.Size * Features.FpfhBinCount, "FPFH must have one descriptor per source point");
        CheckFeatureValues(fpfh, Features.ComputeFpfh(cloud, NormalRadius, FpfhRadius), 0, "Default FPFH");
        double fpfhError = CheckFeatureValues(fpfh, parallelFpfh, fpfhTolerance, "FPFH");

        using var normalCloud = Features.EstimateNormalCloud(cloud, NormalRadius, threadCount: ParallelFeatureThreads);
        var shot = Features.ComputeShot352(cloud, normalCloud, ShotRadius, threadCount: 1);
        var parallelShot = Features.ComputeShot352(cloud, normalCloud, ShotRadius, threadCount: ParallelFeatureThreads);
        Require(shot.Length == cloud.Size * Features.ShotBinCount, "SHOT must have one descriptor per source point");
        CheckFeatureValues(shot, Features.ComputeShot352(cloud, normalCloud, ShotRadius), 0, "Default SHOT");
        double shotError = CheckFeatureValues(shot, parallelShot, shotTolerance, "SHOT");

        var expectedSubsetShot = new float[indices.Length * Features.ShotBinCount];
        for (int i = 0; i < indices.Length; ++i)
            Array.Copy(shot, indices[i] * Features.ShotBinCount, expectedSubsetShot,
                i * Features.ShotBinCount, Features.ShotBinCount);
        var subsetShot = Features.ComputeShot352(cloud, normalCloud, ShotRadius, indices, out var parallelFrames,
            threadCount: ParallelFeatureThreads);
        CheckFeatureValues(expectedSubsetShot, subsetShot, shotTolerance, "Indexed SHOT");
        Features.ComputeShot352(cloud, normalCloud, ShotRadius, indices, out var serialFrames, threadCount: 1);
        Require(parallelFrames.Length == indices.Length, "BOARD frames must follow the SHOT index count");
        for (int i = 0; i < indices.Length; ++i)
            Require(serialFrames[i].Equals(parallelFrames[i]), "BOARD frames must follow the SHOT index order");

        Expect<ArgumentOutOfRangeException>(() => Features.EstimateNormals(cloud, NormalRadius, threadCount: 0));
        Expect<ArgumentOutOfRangeException>(() => Features.ComputeFpfh(cloud, NormalRadius, FpfhRadius, threadCount: -1));
        Expect<ArgumentOutOfRangeException>(() => Features.ComputeShot352(cloud, normalCloud, ShotRadius, threadCount: 0));

        Console.WriteLine($"OpenMP available {hasOpenMp}, max absolute differences at 1 vs {ParallelFeatureThreads} requested " +
            $"threads: normals {normalError:G5}, FPFH {fpfhError:G5}, SHOT {shotError:G5}");
    }

    private static void BenchmarkParallelFeatures()
    {
        BenchmarkFeatureRelief(33, 29);
        BenchmarkFeatureRelief(120, 120);
    }

    private static void BenchmarkFeatureRelief(int width, int height)
    {
        const int repetitions = 5;
        using var cloud = CreateFeatureRelief(width, height);
        using var normals = Features.EstimateNormalCloud(cloud, NormalRadius, threadCount: 1);
        bool hasOpenMp = Features.IsOpenMpAvailable;
        Console.WriteLine($"Feature benchmark: {cloud.Size} fixed points, OpenMP available {hasOpenMp}, " +
            $"1 vs {ParallelFeatureThreads} requested threads, {repetitions} samples per path, median elapsed time");

        MeasureFeaturePath("Normals", threads => Features.EstimateNormals(cloud, NormalRadius, threadCount: threads),
            (a, b) => CheckNormals(a, b, hasOpenMp ? 1e-5 : 0, "Benchmark normals"), repetitions);
        MeasureFeaturePath("FPFH", threads => Features.ComputeFpfh(cloud, NormalRadius, FpfhRadius, threadCount: threads),
            (a, b) => CheckFeatureValues(a, b, hasOpenMp ? 1e-4 : 0, "Benchmark FPFH"), repetitions);
        MeasureFeaturePath("SHOT", threads => Features.ComputeShot352(cloud, normals, ShotRadius, threadCount: threads),
            (a, b) => CheckFeatureValues(a, b, hasOpenMp ? 1e-5 : 0, "Benchmark SHOT"), repetitions);
    }

    private static void MeasureFeaturePath<T>(string name, Func<int, T> compute, Func<T, T, double> compare, int repetitions)
    {
        compute(1);
        compute(ParallelFeatureThreads);
        var serialTimes = new double[repetitions];
        var parallelTimes = new double[repetitions];
        double maxError = 0;

        T Time(int threads, out double milliseconds)
        {
            var timer = Stopwatch.StartNew();
            T result = compute(threads);
            milliseconds = timer.Elapsed.TotalMilliseconds;
            return result;
        }

        for (int sample = 0; sample < repetitions; ++sample)
        {
            T serial;
            T parallel;
            // Alternate path order to reduce bias from runtime and machine state.
            if (sample % 2 == 0)
            {
                serial = Time(1, out serialTimes[sample]);
                parallel = Time(ParallelFeatureThreads, out parallelTimes[sample]);
            }
            else
            {
                parallel = Time(ParallelFeatureThreads, out parallelTimes[sample]);
                serial = Time(1, out serialTimes[sample]);
            }
            maxError = Math.Max(maxError, compare(serial, parallel));
        }

        Array.Sort(serialTimes);
        Array.Sort(parallelTimes);
        var serialMedian = serialTimes[repetitions / 2];
        var parallelMedian = parallelTimes[repetitions / 2];
        Console.WriteLine($"{name}: serial {serialMedian:F2} ms, {ParallelFeatureThreads} requested threads " +
            $"{parallelMedian:F2} ms, speedup {serialMedian / parallelMedian:F2}x, max absolute difference {maxError:G5}");
    }

    private static PointCloudXYZ CreateFeatureRelief(int width, int height)
    {
        var points = new PointXYZ[width * height];
        for (int i = 0; i < width; ++i)
            for (int j = 0; j < height; ++j)
            {
                double x = .01 * (i - width / 2 + .2 + .04 * Math.Cos(i + j));
                double y = .01 * (j - height / 2 + .3 + .05 * Math.Sin(i - j));
                double z = 1 + .02 * Math.Sin(32 * x + 11 * y) + .013 * Math.Cos(47 * y - 9 * x)
                    + .01 * Math.Sin(90 * x * y + 17 * x);
                points[i * height + j] = new PointXYZ((float)x, (float)y, (float)z);
            }
        var cloud = new PointCloudXYZ();
        cloud.AddRange(points);
        return cloud;
    }

    private static double CheckNormals(PointNormal[] expected, PointNormal[] actual, double tolerance, string name)
    {
        float[] Pack(PointNormal[] normals)
        {
            var components = new float[normals.Length * 4];
            for (int i = 0; i < normals.Length; ++i)
            {
                components[i * 4] = normals[i].X;
                components[i * 4 + 1] = normals[i].Y;
                components[i * 4 + 2] = normals[i].Z;
                components[i * 4 + 3] = normals[i].Curvature;
            }
            return components;
        }

        return CheckFeatureValues(Pack(expected), Pack(actual), tolerance, name);
    }

    private static double CheckFeatureValues(float[] expected, float[] actual, double tolerance, string name)
    {
        Require(expected.Length == actual.Length, name + " result size differs");
        double maxError = 0;
        bool hasSignal = false;
        for (int i = 0; i < expected.Length; ++i)
        {
            if (float.IsNaN(expected[i]) && float.IsNaN(actual[i]))
                continue;
            if (float.IsNaN(expected[i]) || float.IsNaN(actual[i]) || float.IsInfinity(expected[i]) || float.IsInfinity(actual[i]))
                throw new InvalidOperationException($"{name} value validity differs at offset {i}");
            hasSignal |= expected[i] != 0;
            maxError = Math.Max(maxError, Math.Abs((double)expected[i] - actual[i]));
        }
        Require(hasSignal, name + " has no nonzero finite values");
        Require(maxError <= tolerance, $"{name} maximum absolute difference {maxError:G5} exceeds {tolerance:G5}");
        return maxError;
    }
}
