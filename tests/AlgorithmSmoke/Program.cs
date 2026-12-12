using System;
using System.Linq;
using PclCSharp;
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

    private static void Main()
    {
        TestNormalSegmentation();
        TestRoundModels();
        TestSubsets();
        TestOctreeChanges();
        TestNarfBufferGrowth();
        Console.WriteLine("Algorithm tests passed on " + Environment.Version);
    }

    private static void TestRoundModels()
    {
        using var xy = new PointCloudXYZ();
        using var tilted = new PointCloudXYZ();
        using var cone = new PointCloudXYZ();
        using var normals = new PointCloudNormal();
        const double angle = Math.PI / 6;
        for (int i = 0; i < 128; ++i)
        {
            double theta = i * 2 * Math.PI / 128;
            double x = Math.Cos(theta), y = Math.Sin(theta);
            xy.Push(x, y, i);
            tilted.Push(x, .8 * y, .6 * y);
            double h = 1 + (i % 5) * .25, r = h * Math.Tan(angle);
            cone.Push(r * x, r * y, h);
            normals.Push(Math.Cos(angle) * x, Math.Cos(angle) * y, -Math.Sin(angle), 0);
        }
        var flat = SampleConsensus.FitModel(xy, ConsensusModel.Circle2D, .005);
        Require(flat.Inliers.Length == 128 && Math.Abs(flat.Coefficients[2] - 1) < .001, "XY circle");
        var circle = SampleConsensus.FitCircle(tilted, ConsensusModel.Circle3D, .005,
            minRadius: .9, maxRadius: 1.1, optimizeCoefficients: false);
        Require(circle.Inliers.Length == 128 && Math.Abs(circle.Coefficients[3] - 1) < .001 &&
            Math.Abs(Math.Abs(circle.Coefficients[6]) - .8) < .001, "3D circle");
        Require(SampleConsensus.FitCircle(xy, ConsensusModel.Circle2D, .005, minRadius: 2).Inliers.Length == 0,
            "Minimum radius");
        var fit = SampleConsensus.FitCone(cone, normals, .005, minOpeningAngle: .4, maxOpeningAngle: .6);
        Require(fit.Inliers.Length == 128 && Math.Abs(fit.Coefficients[6] - angle) < .001, "Cone half-angle");
        Require(SampleConsensus.FitModel(cone, normals, ConsensusModel.Cone, .005).Inliers.Length == 128, "Default cone");
        Expect<ArgumentOutOfRangeException>(() => SampleConsensus.FitCone(cone, normals, .01, maxOpeningAngle: 90));
        Expect<ArgumentOutOfRangeException>(() => SampleConsensus.FitCircle(xy, ConsensusModel.Circle2D, .01,
            minRadius: 1, maxRadius: 1));
    }

    private static void TestSubsets()
    {
        using var cloud = new PointCloudXYZ();
        var xs = new[] { .1, 4.0, .125, 3.0, -2.0, .25, 1.0, .125 };
        foreach (var x in xs) cloud.Push(x, 0, 0);
        var rows = new[] { 4, 7, 1, 2, 6, 1 };
        var expected = rows.Distinct().OrderBy(i => xs[i] * xs[i]).ToArray();
        void Check(int[] ids, float[] distances, int n)
        {
            Require(ids.OrderBy(i => i).SequenceEqual(expected.Take(n).OrderBy(i => i)), "Original indices");
            Require(distances.Length == n && ids.Select((id, i) => distances[i] == xs[id] * xs[id]).All(b => b),
                "Squared distance pairing");
        }
        using var kd = new KdTreeIndex(cloud, rows);
        using var oct = new OctreeIndex(cloud, .5, rows);
        KdTreeSearch.NearestKSearch(cloud, rows, 0, 0, 0, 3, out var ids, out var d);
        Check(ids, d, 3);
        OctreeSearch.NearestKSearch(cloud, .5, rows, 0, 0, 0, 3, out ids, out d);
        Check(ids, d, 3);
        KdTreeSearch.RadiusSearch(cloud, rows, 0, 0, 0, 2.1, 8, out ids, out d);
        Check(ids, d, 4);
        OctreeSearch.RadiusSearch(cloud, .5, rows, 0, 0, 0, 2.1, 8, out ids, out d);
        Check(ids, d, 4);
        Require(OctreeSearch.VoxelSearch(cloud, .5, rows, .125, 0, 0).SequenceEqual(new[] { 2, 7 }), "Subset voxel");
        Require(OctreeSearch.VoxelSearch(cloud, .5, .125, 0, 0).Length >= 2, "Full voxel");
        Expect<ArgumentException>(() => new KdTreeIndex(cloud, Array.Empty<int>()));
        Expect<ArgumentNullException>(() => new OctreeIndex(cloud, .5, null));
        Expect<ArgumentOutOfRangeException>(() => new KdTreeIndex(cloud, new[] { -1 }));
        Expect<ArgumentOutOfRangeException>(() => new OctreeIndex(cloud, .5, new[] { cloud.Size }));
        rows[0] = 0;
        cloud.Clear();
        kd.NearestKSearch(0, 0, 0, 12, out ids, out d);
        Check(ids, d, 5);
        oct.RadiusSearch(0, 0, 0, 1.25, 10, out ids, out d);
        Check(ids, d, 3);
        Require(oct.VoxelSearch(.125, 0, 0).SequenceEqual(new[] { 2, 7 }), "Snapshot");
    }

    private static void TestOctreeChanges()
    {
        Expect<ArgumentOutOfRangeException>(() => new OctreePointCloudChangeDetector(double.NaN));
        using var detector = new OctreePointCloudChangeDetector(resolution: 0.5);
        using var frame = new PointCloudXYZ();
        frame.Push(0.1, 0, 0);
        Require(detector.Update(frame).Length == 0, "First frame");
        frame[0] = new PointXYZ(0.4f, 0, 0);
        Require(detector.Update(frame).Length == 0, "Movement in same voxel");
        frame.Push(5.1, 0, 0);
        frame.Push(-0.1, 0, 0);
        frame.Push(5.2, 0, 0);
        Require(detector.Update(frame, 2).SequenceEqual(new[] { 1, 3 }), "Current indices");
        Require(detector.Update(frame).Length == 0, "Unchanged frame");
        frame.Clear();
        Require(detector.Update(frame).Length == 0, "Empty baseline");
        frame.Push(-0.1, 0, 0);
        Require(detector.Update(frame).SequenceEqual(new[] { 0 }), "Empty to populated");
        detector.Reset();
        frame.Push(6, 0, 0);
        Require(detector.Update(frame).Length == 0, "Reset");
        Expect<ArgumentOutOfRangeException>(() => detector.Update(frame, 0));
        detector.Dispose();
        Expect<ObjectDisposedException>(() => detector.Update(frame));
        Expect<ObjectDisposedException>(() => detector.Reset());
    }

    private static void TestNarfBufferGrowth()
    {
        // Two overlapping depth planes form a symmetric cross. Multiple dominant
        // orientations at corners force a second call with a larger buffer.
        using var cloud = new PointCloudXYZ();
        for (int x = -50; x <= 50; ++x)
            for (int y = -50; y <= 50; ++y)
            {
                double z = Math.Abs(x) <= 8 || Math.Abs(y) <= 8 ? 1.6 : 2.0;
                cloud.Push(x * 0.01 * z, y * 0.01 * z, z);
            }
        using var range = RangeImage.FromPointCloud(cloud);
        bool grew = false;
        foreach (double size in new[] { 0.2, 0.3, 0.5 })
        {
            var indices = NarfKeypoint.Compute(range, size, minInterest: 0.1);
            var descriptors = NarfDescriptor.Compute(range, indices, size);
            Require(descriptors.Length > 0 && descriptors.All(d => d.Descriptor.Length == 36),
                "Missing or incomplete NARF descriptors");
            grew |= descriptors.Length > indices.Length;
            Console.WriteLine($"NARF {size}: {indices.Length} keypoints, {descriptors.Length} descriptors");
        }
        Require(grew, "NARF test did not exercise the managed buffer retry");
    }

    private static void TestNormalSegmentation()
    {
        using var cloud = new PointCloudXYZ();
        for (int x = 0; x < 10; ++x)
            for (int y = 0; y < 10; ++y) cloud.Push(x, y, 1);
        Expect<ArgumentOutOfRangeException>(() => Features.EstimateNormalsKSearch(cloud, 2));
        Expect<ArgumentOutOfRangeException>(() => Features.EstimateNormalsKSearch(cloud, 101));
        using var normals = Features.EstimateNormalCloudKSearch(cloud, 12);
        var plane = SampleConsensus.FitModel(cloud, normals, ConsensusModel.NormalPlane, 0.01,
            optimizeCoefficients: false);
        Require(plane.Inliers.Length == cloud.Size && Math.Abs(plane.Coefficients[2]) > 0.99, "Plane");
        Expect<ArgumentException>(() => SampleConsensus.FitModel(cloud, normals, ConsensusModel.Cylinder,
            0.01, minRadius: 1, maxRadius: 0.5));
        Expect<ArgumentException>(() => SampleConsensus.FitModel(cloud, normals, ConsensusModel.NormalPlane,
            0.01, normalDistanceWeight: double.NaN));

        using var tube = new PointCloudXYZ();
        using var radial = new PointCloudNormal();
        for (int i = 0; i < 128; ++i)
        {
            double angle = i * 2 * Math.PI / 32;
            tube.Push(Math.Cos(angle), Math.Sin(angle), i / 32);
            radial.Push(Math.Cos(angle), Math.Sin(angle), 0, i / 256.0);
        }
        var fit = SampleConsensus.FitModel(tube, radial, ConsensusModel.Cylinder,
            0.01, minRadius: 0.9, maxRadius: 1.1);
        Require(fit.Inliers.Length == tube.Size && Math.Abs(fit.Coefficients[6] - 1) < 0.001, "Cylinder");
        using var subset = new PointCloudNormal();
        Filter.ExtractIndices(radial, subset, new[] { 9, 2, 9 });
        Require(subset.Size == 2 && subset[0].Curvature == 9f / 256 && subset[1].Curvature == 2f / 256, "Order");
        Expect<ArgumentException>(() => Filter.ExtractIndices(radial, subset, new[] { 128 }));
        Expect<ArgumentException>(() => SampleConsensus.FitModel(tube, subset, ConsensusModel.Cylinder, 0.01));
        Filter.ExtractIndices(radial, radial, new[] { 9, 2, 9 }, negative: true);
        Require(radial.Size == 126 && radial[2].Curvature == 3f / 256, "Complement");
        tube.ReSize(1);
        radial.Resize(1);
        var empty = SampleConsensus.FitModel(tube, radial, ConsensusModel.Cylinder, 0.01);
        Require(empty.Inliers.Length == 0 && empty.Coefficients.Length == 0, "No fit");
    }
}
