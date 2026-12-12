using System;
using System.Diagnostics;
using PointCloudSharp;

internal static class Program
{
    private static void Require(bool condition, string message)
    {
        if (!condition) throw new InvalidOperationException(message);
    }

    private static void Expect<T>(Action action) where T : Exception
    {
        try { action(); }
        catch (T) { return; }
        throw new InvalidOperationException("Expected " + typeof(T).Name);
    }

    private static void Main(string[] args)
    {
        TestXYZ();
        TestFields();
        Console.WriteLine("Point buffer tests passed on " + Environment.Version);
#if NET8_0_OR_GREATER
        if (Array.IndexOf(args, "--measure") >= 0) Measure();
#endif
    }

    private static void TestXYZ()
    {
        var cloud = new PointCloudXYZ();
        using (cloud)
        {
            var a = new PointXYZ(1, 2, 3);
            var b = new PointXYZ(-4, 5, 6);
            Require(cloud.ToArray().Length == 0, "Empty cloud");
            Expect<ArgumentNullException>(() => cloud.AddRange((PointXYZ[])null));
            Expect<ArgumentNullException>(() => cloud.CopyTo((PointXYZ[])null));
            Expect<ArgumentOutOfRangeException>(() => cloud[0] = a);
            cloud.Push(4, 5, 6);
            cloud.Add(a);
            cloud.AddRange(new[] { a, b });
            Require(cloud.Size == 4 && cloud.Width == 4 && cloud.Height == 1, "Append dimensions");
            Require(cloud[0].X == 4 && cloud.GetX(3) == -4 && cloud.GetZ(2) == 3, "Native XYZ layout");
            cloud.SetSize(2, 2);
            var snapshot = cloud.ToArray();
            cloud[1] = b;
            cloud.AddRange(Array.Empty<PointXYZ>());
            Require(snapshot[1].X == 1 && cloud.GetX(1) == -4, "Independent snapshot");
            Require(cloud.Width == 2 && cloud.Height == 2, "Organized dimensions changed");
            Expect<ArgumentOutOfRangeException>(() => { var ignored = cloud[-1]; });
            Expect<ArgumentOutOfRangeException>(() => cloud[cloud.Size] = a);
            var shortBuffer = new[] { a };
            Expect<ArgumentException>(() => cloud.CopyTo(shortBuffer));
            Require(shortBuffer[0].X == 1, "Partial write to short buffer");
            var destination = new PointXYZ[6];
            destination[4] = b;
            Require(cloud.CopyTo(destination) == 4 && destination[4].X == -4, "Trailing data overwritten");
#if NET8_0_OR_GREATER
            Span<PointXYZ> scratch = stackalloc PointXYZ[6];
            scratch[0] = b;
            scratch[5] = a;
            Require(cloud.CopyTo(scratch.Slice(1, 4)) == 4, "Span count");
            Require(scratch[0].X == -4 && scratch[1].X == 4 && scratch[5].X == 1, "Span bounds");
            cloud.AddRange(scratch.Slice(2, 2));
            Require(cloud.Size == 6 && cloud[4].X == -4 && cloud[5].X == 1, "Span append");
#endif
            cloud.Add(new PointXYZ(float.NaN, 0, 1));
            Require(!cloud.IsDense && cloud.Height == 1 && float.IsNaN(cloud[cloud.Size - 1].X), "NaN metadata");
        }
        Expect<ObjectDisposedException>(() => cloud.Add(default));
        Expect<ObjectDisposedException>(() => cloud.CopyTo(Array.Empty<PointXYZ>()));
    }

    private static void TestFields()
    {
        // Cross-check the new layouts against independent legacy native accessors.
        var values = new double[7];
        using (var cloud = new PointCloudXYZI())
        {
            cloud.AddRange(new[] { new PointXYZI(1, 2, 3, -4.5f) });
            PointCloudXYZI.GetPoint(cloud.PointCloudXYZIPointer, 0, values);
            Require(values[3] == -4.5 && cloud.ToArray()[0].Intensity == -4.5f, "Intensity");
        }
        using (var cloud = new PointCloudXYZRGB())
        {
            cloud.Push(1, 2, 3, 1, 2, 255);
            cloud.Add(new PointXYZRGB(4, 5, 6, 241, 72, 3));
            var points = cloud.ToArray();
            Require(points[0].R == 1 && points[0].B == 255 && points[1].X == 4, "RGB stride");
            PointCloudXYZRGB.GetPoint(cloud.PointCloudXYZRGBPointer, 1, values);
            Require(values[3] == 241 && values[4] == 72 && values[5] == 3, "RGB channel order");
            cloud.GetPointValues(1, out var x, out _, out _, out var r, out _, out var b);
            Require(x == 4 && r == 241 && b == 3, "Legacy RGB read");
            cloud.GetPointValues(2, out x, out _, out _, out r, out _, out b);
            Require(x == 0 && r == 0 && b == 0, "Legacy missing point");
        }
        using (var cloud = new PointCloudXYZRGBA())
        {
            cloud.Add(default);
            cloud[0] = new PointXYZRGBA(1, 2, 3, 17, 93, 214, 39);
            PointCloudXYZRGBA.GetPoint(cloud.PointCloudXYZRGBAPointer, 0, values);
            Require(values[3] == 17 && values[5] == 214 && values[6] == 39 && cloud[0].A == 39, "RGBA");
        }
        using (var cloud = new PointCloudNormal())
        {
            cloud.Add(new Normal(1, 2, 3, 0.5f));
            Require(cloud.ExportToFloatArray()[3] == 0.5f && cloud[0].NormalY == 2, "Normal");
        }
        using (var cloud = new PointCloudPointNormal())
        {
            cloud.Add(new PointXYZNormal(1, 2, 3, 4, 5, 6, 7));
            PointCloudPointNormal.GetPoint(cloud.PointCloudPointNormalPointer, 0, values);
            for (int i = 0; i < 7; ++i) Require(values[i] == i + 1, "Point and normal field " + i);
            Require(cloud[0].NormalZ == 6 && cloud[0].Curvature == 7, "Point normal");
        }
        using (var cloud = new PointCloudWithRange())
        {
            cloud.Add(new PointWithRange(1, 2, 3, 4));
            PointCloudWithRange.GetPoint(cloud.PointCloudWithRangePointer, 0, values);
            Require(values[3] == 4 && cloud[0].Range == 4, "Range");
        }
    }

#if NET8_0_OR_GREATER
    private static void Measure()
    {
        const int count = 1_000_000;
        using var cloud = new PointCloudXYZ();
        var buffer = new PointXYZ[count];
        for (int i = 0; i < count; i++) buffer[i] = new PointXYZ(i, i + 1, i + 2);
        cloud.AddRange(buffer);

        double Sum(bool batch)
        {
            double sum = 0;
            if (batch)
            {
                cloud.CopyTo(buffer);
                foreach (var p in buffer) sum += (double)p.X + p.Y + p.Z;
            }
            else
            {
                for (int i = 0; i < count; i++) sum += cloud.GetX(i) + cloud.GetY(i) + cloud.GetZ(i);
            }
            return sum;
        }

        double expected = Sum(false);
        Require(expected == Sum(true), "Batch checksum");
        foreach (bool batch in new[] { false, true })
        {
            var times = new double[5];
            var timer = new Stopwatch();
            for (int i = 0; i < times.Length; ++i)
            {
                timer.Restart();
                Require(Sum(batch) == expected, "Checksum changed");
                timer.Stop();
                times[i] = timer.Elapsed.TotalMilliseconds;
            }
            Array.Sort(times);
            Console.WriteLine($"{(batch ? "CopyTo" : "GetX/Y/Z")} + sum, {count} points, median {times[2]:F2} ms");
        }

        using var rgb = new PointCloudXYZRGB();
        rgb.Add(new PointXYZRGB(1, 2, 3, 4, 5, 6));
        for (int i = 0; i < 10000; i++) rgb.GetPointValues(0, out _, out _, out _, out _, out _, out _);
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < count; i++) rgb.GetPointValues(0, out _, out _, out _, out _, out _, out _);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        Console.WriteLine($"RGB GetPointValues, {count} calls, {allocated} managed bytes");
    }
#endif
}
