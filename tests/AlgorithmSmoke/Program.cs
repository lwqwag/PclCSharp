using System;
using System.IO;
using System.Linq;
using PclCSharp;
using PointCloudSharp;

internal static partial class Program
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
        if (args.Length == 1 && args[0] == "--benchmark-features")
        {
            BenchmarkParallelFeatures();
            return;
        }

        TestParallelFeatures();
        TestRecognition();
        TestPrerejectiveRegistration();
        TestCurvatureWeightedCorrespondences();
        TestIncrementalRegistration();
        TestMlsNormals();
        TestPcdFilters();
        if (args.Length > 0) TestTableScene(args[0]);
        TestNormalSegmentation();
        TestClusterIndices();
        TestRoundModels();
        TestSubsets();
        TestOctreeChanges();
        TestOctreeCompression();
        TestRangeImageSensorPose();
        TestNarfBufferGrowth();
        Console.WriteLine("Algorithm tests passed on " + Environment.Version);
    }

    private static void TestClusterIndices()
    {
        using var cloud = new PointCloudXYZ();
        for (int i = 0; i < 4; ++i) cloud.Push(.01 * i, 0, 0);
        for (int i = 0; i < 3; ++i) cloud.Push(1 + .01 * i, 0, 0);
        cloud.Push(2, 0, 0);

        using var clusters = new PointIndices();
        Segmentation.euclideanCluster(cloud.PointCloudXYZPointer, .05, 3, 8, clusters.PointIndicesPointer);
        Require(clusters.Size == 2, "Expected two Euclidean clusters");
        var first = clusters.GetIndices(0);
        var second = clusters.GetIndices(1);
        Require(first.Concat(second).OrderBy(index => index).SequenceEqual(Enumerable.Range(0, 7)),
            "Cluster indices must refer to source rows and omit the isolated point");

        var modified = clusters.GetIndices(0);
        modified[0] = -1;
        Require(clusters.GetIndices(0).SequenceEqual(first), "Cluster indices must be a detached copy");
        Expect<ArgumentOutOfRangeException>(() => clusters.GetIndices(-1));
        Expect<ArgumentOutOfRangeException>(() => clusters.GetIndices(2));
        clusters.Dispose();
        Expect<ObjectDisposedException>(() => clusters.GetIndices(0));
        Require(first.Concat(second).OrderBy(index => index).SequenceEqual(Enumerable.Range(0, 7)),
            "Copies must outlive the native cluster list");
    }

    private static void TestRecognition()
    {
        using var model = new PointCloudXYZ();
        using var scene = new PointCloudXYZ();
        using var partial = new PointCloudXYZ();
        using var wrong = new PointCloudXYZ();
        // Asymmetric relief with a second, unrelated patch in the scene.
        for (int i = -16; i <= 16; ++i)
            for (int j = -14; j <= 14; ++j)
            {
                double x = .01 * (i + .2 + .04 * Math.Cos(i + j));
                double y = .01 * (j + .3 + .05 * Math.Sin(i - j));
                double z = 1 + .02 * Math.Sin(32 * x + 11 * y) + .013 * Math.Cos(47 * y - 9 * x)
                    + .01 * Math.Sin(90 * x * y + 17 * x);
                model.Push(x, y, z);
                scene.Push(.12 - y, x - .06, z);
                // A foreground strip hides part of the model along the same camera rays.
                double scale = i > -10 ? 1 : .8;
                partial.Push(scale * (.12 - y), scale * (x - .06), scale * z);
                wrong.Push(x - .45, y, z);
            }
        for (int i = 0; i < 12; ++i)
            for (int j = 0; j < 11; ++j) scene.Push(.4 + .01 * i, .01 * j, 1.1 + .008 * Math.Sin(i * .7 + j));

        var mi = Keypoints.UniformSamplingIndices(model, .03);
        var si = Keypoints.UniformSamplingIndices(scene, .03);
        using var mn = Features.EstimateNormalCloudKSearch(model, 16);
        using var sn = Features.EstimateNormalCloudKSearch(scene, 16);
        var md = Features.ComputeShot352(model, mn, .065, mi, out var mf);
        var sd = Features.ComputeShot352(scene, sn, .065, si, out var sf);
        Require(md.Length == mi.Length * 352 && sf.Length == si.Length, "Keypoint features");
        var reordered = Features.ComputeShot352(model, mn, .065, new[] { mi[23], mi[7] });
        Require(reordered.Take(352).SequenceEqual(md.Skip(23 * 352).Take(352)) &&
            reordered.Skip(352).SequenceEqual(md.Skip(7 * 352).Take(352)), "Descriptor row order");
        var axes = Features.ComputeBoardReferenceFrames(model, mn, .065, new[] { mi[23], mi[7] });
        Require(axes.Length == 2 && axes[0].Equals(mf[23]) && axes[1].Equals(mf[7]), "BOARD row order");
        var matches = Recognition.MatchShot352(md, sd, .20);
        Require(matches.Length > 10 && matches.All(c => c.QueryIndex < mi.Length && c.MatchIndex < si.Length &&
            c.Distance < .20), "Descriptor matches");
        using var mk = new PointCloudXYZ();
        using var sk = new PointCloudXYZ();
        Filter.ExtractIndices(model, mk, mi);
        Filter.ExtractIndices(scene, sk, si);
        var gc = Recognition.GeometricConsistencyGrouping(mk, sk, matches, .015, 5);
        var hough = Recognition.Hough3DGrouping(mk, mf, sk, sf, matches, .025, 5);
        Console.WriteLine($"SHOT {mi.Length}/{si.Length} keypoints, {matches.Length} matches, GC {gc.Clusters.Length}, Hough {hough.Clusters.Length}");
        // Select by cluster support alone. Ground truth is used only for scoring.
        float[] Strongest(GroupingResult groups)
        {
            Require(groups.Clusters.Length > 0, "Missing pose");
            int best = Enumerable.Range(0, groups.Clusters.Length).OrderByDescending(i => groups.Clusters[i].Length).First();
            return groups.Transformations[best];
        }
        // Rotation error follows from trace(R_expected^T * R).
        bool Correct(float[] t) => (t[4] - t[1] + t[10] - 1) / 2 > Math.Cos(.06) &&
            Math.Abs(t[3] - .12) < .03 && Math.Abs(t[7] + .06) < .03 && Math.Abs(t[11]) < .03;
        var guess = Strongest(gc);
        Require(Correct(guess) && Correct(Strongest(hough)), "Model-to-scene pose");
        using var refined = new PointCloudXYZ();
        var fit = Registration.IterativeClosestPoint(model, scene, refined, .025, initialTransform: guess);
        Require(fit.Converged && Correct(fit.Transformation), "ICP refinement");
        var keep = Recognition.GlobalHypothesesVerification(scene, new[] { wrong, refined });
        Require(keep.SequenceEqual(new[] { false, true }), "Hypothesis order " + string.Join(",", keep));
        var visible = Recognition.GlobalHypothesesVerification(partial, new[] { refined, wrong }, useOcclusion: true);
        Require(visible.SequenceEqual(new[] { true, false }), "Partially visible hypothesis " + string.Join(",", visible));
        Expect<ArgumentOutOfRangeException>(() => Features.ComputeShot352(model, mn, .05, new[] { model.Size }));
        Expect<ArgumentException>(() => Recognition.MatchShot352(new float[7], sd));
        Expect<ArgumentOutOfRangeException>(() => Recognition.GlobalHypothesesVerification(scene, new[] { refined }, normalRadius: 0));
        Require(Recognition.GlobalHypothesesVerification(scene, Array.Empty<PointCloudXYZ>()).Length == 0, "No candidates");
    }

    private static void TestPrerejectiveRegistration()
    {
        const double angle = 2 * Math.PI / 3;
        const double tx = .8, ty = -.45, tz = .16;
        const double normalRadius = .026, featureRadius = .055;
        const double coarseDistance = .012, fineDistance = .025;
        const float minimumOverlap = .7f;
        double cos = Math.Cos(angle), sin = Math.Sin(angle);

        using var source = new PointCloudXYZ();
        using var target = new PointCloudXYZ();
        using var lowOverlap = new PointCloudXYZ();
        for (int i = -16; i <= 16; ++i)
            for (int j = -14; j <= 14; ++j)
            {
                double x = .01 * (i + .2 + .04 * Math.Cos(i + j));
                double y = .01 * (j + .3 + .05 * Math.Sin(i - j));
                double z = 1.4 + .02 * Math.Sin(32 * x + 11 * y) + .013 * Math.Cos(47 * y - 9 * x)
                    + .01 * Math.Sin(90 * x * y + 17 * x);
                source.Push(x, y, z);
                double shiftedX = cos * x - sin * y + tx;
                double shiftedY = sin * x + cos * y + ty;
                target.Push(shiftedX, shiftedY, z + tz + .0002 * Math.Sin(i * 17 + j * 23));
                // Only this dense corner patch is shared by the low-overlap pair.
                if (i <= -10 && j <= -8)
                    lowOverlap.Push(shiftedX, shiftedY, z + tz);
            }
        for (int i = 0; i < 7; ++i)
            for (int j = 0; j < 7; ++j)
                target.Push(1.3 + .01 * i, -.1 + .01 * j, 1.7 + .005 * Math.Sin(.5 * i + j));
        int sourceCount = source.Size;

        (double Rotation, double Translation) PoseError(float[] matrix)
        {
            // Measure the relative rotation with atan2 to retain accuracy for small angles.
            double trace = cos * (matrix[0] + matrix[5]) + sin * (matrix[4] - matrix[1]) + matrix[10];
            double skewX = matrix[9] + sin * matrix[2] - cos * matrix[6];
            double skewY = cos * matrix[2] + sin * matrix[6] - matrix[8];
            double skewZ = cos * (matrix[4] - matrix[1]) - sin * (matrix[0] + matrix[5]);
            double rotation = Math.Atan2(Math.Sqrt(skewX * skewX + skewY * skewY + skewZ * skewZ), trace - 1);
            double dx = matrix[3] - tx, dy = matrix[7] - ty, dz = matrix[11] - tz;
            return (rotation, Math.Sqrt(dx * dx + dy * dy + dz * dz));
        }

        using var output = new PointCloudXYZ();
        Require(!Registration.IterativeClosestPoint(source, target, output, fineDistance).Converged,
            "The large initial displacement should defeat ICP without a guess");

        var coarse = Registration.SampleConsensusPrerejective(source, target, output,
            normalRadius, featureRadius, coarseDistance, inlierFraction: minimumOverlap);
        Require(coarse.Converged && output.Size == sourceCount, "FPFH prerejective alignment did not converge");
        var coarseError = PoseError(coarse.Transformation);
        Require(coarseError.Rotation < .20 && coarseError.Translation < .06,
            $"Coarse source-to-target error: rotation {coarseError.Rotation:G4} rad, translation {coarseError.Translation:G4}");

        var refined = Registration.PrerejectiveThenIcp(source, target, output,
            normalRadius, featureRadius, coarseDistance, fineDistance, inlierFraction: minimumOverlap);
        Require(refined.Converged && output.Size == sourceCount, "Coarse-to-fine ICP did not converge");
        var refinedError = PoseError(refined.Transformation);
        double pairedSquaredError = 0;
        for (int i = 0; i < sourceCount; ++i)
        {
            var actual = output[i];
            var expected = target[i];
            double dx = actual.X - expected.X, dy = actual.Y - expected.Y, dz = actual.Z - expected.Z;
            pairedSquaredError += dx * dx + dy * dy + dz * dz;
        }
        double rms = Math.Sqrt(pairedSquaredError / sourceCount);
        string refinedErrors = $"Prerejective + ICP: rotation error {refinedError.Rotation:G4} rad, translation error {refinedError.Translation:G4}, RMS {rms:G4}";
        Require(refinedError.Rotation < .02 && refinedError.Translation < .004 && rms < .0015, refinedErrors);
        Console.WriteLine(refinedErrors);

        output.Clear();
        output.Push(19, -27, 51);
        var identity = new float[] { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
        void CheckFailure(RegistrationResult result, string scenario)
        {
            Require(!result.Converged && result.Transformation.SequenceEqual(identity) &&
                double.IsPositiveInfinity(result.FitnessScore), $"{scenario} should report no usable pose");
            Require(output.Size == 1, "Rejected alignment changed the caller's output size");
            var sentinel = output[0];
            Require(sentinel.X == 19 && sentinel.Y == -27 && sentinel.Z == 51,
                "Rejected alignment changed the caller's output point");
        }

        // The target's deterministic noise exceeds this ICP cutoff, even with a usable coarse pose.
        const double tinyFineDistance = 1e-9;
        using var rejectedIcpOutput = new PointCloudXYZ();
        Require(!Registration.IterativeClosestPoint(source, target, rejectedIcpOutput, tinyFineDistance,
                initialTransform: coarse.Transformation).Converged,
            "The ICP cutoff should reject correspondence after successful coarse alignment");
        CheckFailure(Registration.PrerejectiveThenIcp(source, target, output,
            normalRadius, featureRadius, coarseDistance, tinyFineDistance, inlierFraction: minimumOverlap),
            "Failed ICP refinement");

        Require(lowOverlap.Size == 49 && lowOverlap.Size < .06 * sourceCount, "The low-overlap fixture must share only a small patch");
        CheckFailure(Registration.SampleConsensusPrerejective(source, lowOverlap, output,
            normalRadius, featureRadius, coarseDistance, maxIterations: 1000, inlierFraction: minimumOverlap),
            "Low overlap during coarse alignment");
        CheckFailure(Registration.PrerejectiveThenIcp(source, lowOverlap, output,
            normalRadius, featureRadius, coarseDistance, fineDistance, maxIterations: 1000, inlierFraction: minimumOverlap),
            "Low overlap during coarse-to-fine alignment");

        Expect<ArgumentOutOfRangeException>(() => Registration.SampleConsensusPrerejective(source, target, output,
            normalRadius, featureRadius, coarseDistance, inlierFraction: 1.01f));
        Expect<ArgumentOutOfRangeException>(() => Registration.PrerejectiveThenIcp(source, target, output,
            normalRadius, featureRadius, coarseDistance, double.NaN));
    }

    private static void TestCurvatureWeightedCorrespondences()
    {
        const float shift = .018f;
        const double tolerance = .0002;
        const float curvature = .12f;
        using var source = new PointCloudPointNormal();
        using var target = new PointCloudPointNormal();
        using var output = new PointCloudPointNormal();
        for (int i = 0; i < 8; ++i)
        {
            double x = (i & 1) * .13 + .007 * Math.Sin(i);
            double y = ((i >> 1) & 1) * .18;
            double z = ((i >> 2) & 1) * .16;
            source.Push(x, y, z, 0, 0, 1, curvature);
            target.Push(x, y, z, 0, 0, 1, .3);
            target.Push(x + shift, y, z, 0, 0, 1, curvature);
        }

        var xyzOnly = Registration.IterativeClosestPointNonLinear(source, target, output, .045, curvatureWeight: 0);
        Require(xyzOnly.Converged && Math.Abs(xyzOnly.Transformation[3]) < tolerance,
            "Zero curvature weight should select the coincident target points");

        var guess = new float[] { 1, 0, 0, .004f, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
        var weighted = Registration.IterativeClosestPointNonLinear(source, target, output, .045,
            curvatureWeight: 1, initialTransform: guess);
        Require(weighted.Converged && Math.Abs(weighted.Transformation[3] - shift) < tolerance &&
            Math.Abs(weighted.Transformation[7]) < tolerance && Math.Abs(weighted.Transformation[11]) < tolerance,
            $"Curvature weight should select the shifted targets, converged {weighted.Converged}, " +
            $"translation ({weighted.Transformation[3]:G5}, {weighted.Transformation[7]:G5}, {weighted.Transformation[11]:G5})");
        Require(output.Size == source.Size, "Curvature-weighted output size");
        for (int i = 0; i < output.Size; ++i)
        {
            var actual = output[i];
            var expected = target[2 * i + 1];
            Require(Math.Abs(actual.X - expected.X) < tolerance && Math.Abs(actual.Y - expected.Y) < tolerance &&
                Math.Abs(actual.Z - expected.Z) < tolerance && actual.Curvature == curvature,
                "Weighted ICP should preserve the source curvature and align to the matching target");
        }

        Expect<ArgumentOutOfRangeException>(() => Registration.IterativeClosestPointNonLinear(
            source, target, output, .045, curvatureWeight: float.NaN));
    }

    private static void TestIncrementalRegistration()
    {
        const double maxDistance = .09;
        const float curvatureWeight = .5f;
        const double tx1 = .013, ty1 = -.017, tz1 = .009;
        const double tx2 = -.021, ty2 = .010, tz2 = .014;
        double cz = Math.Cos(.15), sz = Math.Sin(.15);
        double cx = Math.Cos(-.14), sx = Math.Sin(-.14);

        using var frame0 = new PointCloudPointNormal();
        using var frame1 = new PointCloudPointNormal();
        using var frame2 = new PointCloudPointNormal();
        using var rejected = new PointCloudPointNormal();
        for (int i = -2; i <= 2; ++i)
            for (int j = -2; j <= 2; ++j)
                for (int k = -1; k <= 2; ++k)
                {
                    double x = .12 * i + .008 * Math.Sin(3 * j + k);
                    double y = .12 * j + .007 * Math.Cos(2 * i + k);
                    double z = .12 * k + .009 * Math.Sin(i + 3 * j);
                    double nx = .2 + .025 * i, ny = -.3 - .04 * j;
                    double nz = Math.Sqrt(1 - nx * nx - ny * ny);
                    double curvature = .02 + .003 * (i + 2) + .002 * (j + 2) + .001 * (k + 1);
                    frame0.Push(x, y, z, nx, ny, nz, curvature);
                    rejected.Push(x + 5, y, z, nx, ny, nz, curvature);

                    // Generate each local frame by inverting its known pose into the preceding frame.
                    double x1 = cz * (x - tx1) + sz * (y - ty1);
                    double y1 = -sz * (x - tx1) + cz * (y - ty1);
                    double z1 = z - tz1;
                    double nx1 = cz * nx + sz * ny, ny1 = -sz * nx + cz * ny;
                    frame1.Push(x1, y1, z1, nx1, ny1, nz, curvature);
                    frame2.Push(x1 - tx2, cx * (y1 - ty2) + sx * (z1 - tz2),
                        -sx * (y1 - ty2) + cx * (z1 - tz2), nx1, cx * ny1 + sx * nz,
                        -sx * ny1 + cx * nz, curvature);
                }

        var identity = new double[] { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
        var firstPose = new[] { cz, -sz, 0, tx1, sz, cz, 0, ty1, 0, 0, 1, tz1, 0, 0, 0, 1 };
        // Both rotations and translations change, so reversing the multiplication changes the answer.
        var composedPose = new[]
        {
            cz, -sz * cx, sz * sx, cz * tx2 - sz * ty2 + tx1,
            sz, cz * cx, -cz * sx, sz * tx2 + cz * ty2 + ty1,
            0, sx, cx, tz2 + tz1,
            0, 0, 0, 1
        };

        using var output = new PointCloudPointNormal();
        void CheckPose(RegistrationResult fit, double[] expected, string description)
        {
            Require(fit.Converged && fit.Transformation.Length == 16, description + " did not converge");
            double maxError = fit.Transformation.Zip(expected, (a, b) => Math.Abs(a - b)).Max();
            Require(maxError < .001, $"{description} row-major pose error {maxError:G4}");
        }

        double CheckOutput(string description)
        {
            Require(output.Size == frame0.Size, description + " output size");
            double squaredError = 0;
            for (int i = 0; i < frame0.Size; ++i)
            {
                var expected = frame0[i];
                var actual = output[i];
                double dx = actual.X - expected.X, dy = actual.Y - expected.Y, dz = actual.Z - expected.Z;
                squaredError += dx * dx + dy * dy + dz * dz;
                Require(Math.Abs(actual.NormalX - expected.NormalX) < .001 &&
                    Math.Abs(actual.NormalY - expected.NormalY) < .001 &&
                    Math.Abs(actual.NormalZ - expected.NormalZ) < .001 && actual.Curvature == expected.Curvature,
                    description + " normal orientation and curvature");
            }
            double rms = Math.Sqrt(squaredError / frame0.Size);
            Require(rms < .0002, $"{description} paired RMS {rms:G4}");
            return rms;
        }

        var pair = Registration.IterativeClosestPointNonLinear(frame1, frame0, output, maxDistance, curvatureWeight);
        CheckPose(pair, firstPose, "Pairwise nonlinear ICP");
        double pairRms = CheckOutput("Pairwise nonlinear ICP");

        using var sequence = new IncrementalRegistration(maxDistance, curvatureWeight);
        var first = sequence.AddFrame(frame0, output);
        CheckPose(first, identity, "First frame");
        Require(first.FitnessScore == 0, "First frame fitness");
        CheckOutput("First frame");
        var second = sequence.AddFrame(frame1, output);
        CheckPose(second, firstPose, "Second frame");
        CheckOutput("Second frame");

        output.Clear();
        var sentinel = new PointXYZNormal(21, -18, 12, 0, 1, 0, .37f);
        output.Add(sentinel);
        var failure = sequence.AddFrame(rejected, output);
        Require(!failure.Converged && double.IsPositiveInfinity(failure.FitnessScore) &&
            failure.Transformation.SequenceEqual(second.Transformation), "Rejected frame should retain the accepted pose");
        Require(output.Size == 1 && output[0].Equals(sentinel), "Rejected frame should preserve the caller's output");

        frame1.Clear(); // The sequence owns the accepted snapshot while the caller reuses its input buffer.
        var third = sequence.AddFrame(frame2, output);
        CheckPose(third, composedPose, "Third accepted frame");
        double sequenceRms = CheckOutput("Third accepted frame");
        Console.WriteLine($"Nonlinear ICP pair RMS {pairRms:G4}, three-frame RMS {sequenceRms:G4}");
    }

    private static void TestMlsNormals()
    {
        using var input = new PointCloudXYZ();
        using var xyz = new PointCloudXYZ();
        using var output = new PointCloudPointNormal();
        for (int x = -4; x <= 4; ++x)
            for (int y = -4; y <= 4; ++y)
                input.Push(x * .125, y * .125, 1 + x * .0625 - y * .03125);
        input.Push(10, 10, 10);
        Surface.MovingLeastSquares(input, xyz, radius: .45);
        Surface.MovingLeastSquares(input, output, radius: .45);
        Require(output.Size == 81 && xyz.Size == output.Size && input.Size == 82, "MLS isolated point");
        using var positions = output.ToXyz();
        using var normals = output.GetNormals();
        Require(positions.Size == output.Size && normals.Size == output.Size, "MLS split sizes");
        for (int i = 0; i < output.Size; ++i)
        {
            var p = output[i];
            var q = xyz[i];
            var n = normals[i];
            Require(Math.Abs(p.X - q.X) < 1e-5 && Math.Abs(p.Y - q.Y) < 1e-5 &&
                Math.Abs(p.Z - q.Z) < 1e-5 && positions[i].Z == p.Z, "MLS smoothed position");
            var dot = (-2 * p.NormalX + p.NormalY + 4 * p.NormalZ) / Math.Sqrt(21);
            Require(Math.Abs(Math.Abs(dot) - 1) < 1e-4 && Math.Abs(p.Curvature) < 1e-5 &&
                n.NormalX == p.NormalX && n.NormalY == p.NormalY && n.NormalZ == p.NormalZ &&
                n.Curvature == p.Curvature, "MLS normal and curvature");
        }
        Expect<ArgumentOutOfRangeException>(() => Surface.MovingLeastSquares(input, output, double.NaN));
        Expect<ArgumentOutOfRangeException>(() => Surface.MovingLeastSquares(input, output, .45, 0));
        Expect<ArgumentNullException>(() => Surface.MovingLeastSquares(input, (PointCloudPointNormal)null, .45));
        input.Push(double.NaN, 0, 0);
        Expect<ArgumentException>(() => Surface.MovingLeastSquares(input, output, .45));
        Require(output.Size == 81, "Invalid MLS input changed output");
        input.Clear();
        Surface.MovingLeastSquares(input, output, .45);
        Require(output.Size == 0, "MLS empty input");
        output.Dispose();
        Expect<ObjectDisposedException>(() => Surface.MovingLeastSquares(input, output, .45));
    }

    private static void CheckRoundTrip(PcdFields cloud)
    {
        var file = Path.GetTempFileName();
        try
        {
            cloud.Save(file, binary: true);
            using var loaded = PcdFields.Load(file);
            Require(loaded.PointCount == cloud.PointCount && loaded.Fields.Length == cloud.Fields.Length, "PCD shape");
            foreach (var field in cloud.Fields)
            {
                var copy = loaded.FindField(field.Name);
                Require(field.Count == copy.Count && field.DataType == copy.DataType &&
                    cloud.GetFieldBytes(field.Name).SequenceEqual(loaded.GetFieldBytes(field.Name)), "PCD " + field.Name);
            }
        }
        finally { File.Delete(file); }
    }

    private static void TestPcdFilters()
    {
        var path = Path.GetTempFileName();
        try
        {
            File.WriteAllText(path,
                "VERSION 0.7\nFIELDS x y z intensity distance sid\nSIZE 4 4 4 4 4 4\nTYPE F F F F F F\n" +
                "COUNT 1 1 1 1 1 1\nWIDTH 3\nHEIGHT 1\nVIEWPOINT 1 2 3 1 0 0 0\nPOINTS 3\nDATA ascii\n" +
                "0.25 0 0 5 2 99\n0.75 0 0 7 4 55\n2 1 1 20 8 66\n");
            using var input = PcdFields.Load(path);
            input.SetIntField("tag", new[] { 3, 7, 5 }, PcdFields.UInt8);
            input.SetFloatField("channel", new float[] { 100, 200, 300 });
            var vector = new[] { 1.0, double.NaN, 7.0, 8.0, 9.0, 10.0 };
            byte[] bytes = new byte[vector.Length * sizeof(double)];
            Buffer.BlockCopy(vector, 0, bytes, 0, bytes.Length);
            input.SetField("features", bytes, PcdFields.Float64, 2);
            input.SetField("rgb", new byte[] { 0, 1, 2, 0, 1, 2, 3, 0, 4, 5, 6, 0 }, PcdFields.Float32, 1);
            using var all = Filter.ExtractIndices(input, new[] { 2, 1, 2, 0 });
            foreach (var field in input.Fields)
            {
                var data = input.GetFieldBytes(field.Name);
                int size = field.ByteSize;
                Require(all.GetFieldBytes(field.Name).SequenceEqual(new[] { 2, 1, 0 }
                    .SelectMany(i => data.Skip(i * size).Take(size))), "Raw reorder " + field.Name);
            }
            CheckRoundTrip(all);
            using var empty = Filter.ExtractIndices(input, Array.Empty<int>());
            using var none = Filter.VoxelDownSample(empty, .02);
            Require(none.PointCount == 0 && none.Fields.Length == input.Fields.Length, "Empty schema");
            using var rest = Filter.ExtractIndices(input, new[] { 1, 1 }, true);
            Require(rest.GetFloatField("sid").SequenceEqual(new float[] { 99, 66 }), "Complement order");
            Expect<ArgumentOutOfRangeException>(() => Filter.ExtractIndices(input, new[] { 3 }));
            Expect<ArgumentOutOfRangeException>(() => Filter.VoxelDownSample(input, double.NaN));
            Expect<ArgumentException>(() => Filter.VoxelDownSample(input, 1, "missing"));
            Expect<ArgumentException>(() => Filter.VoxelDownSample(input, 1, "x"));
            using var reduced = Filter.VoxelDownSample(input, 1, "channel");
            Require(reduced.GetDoubleField("features").SequenceEqual(new double[] { 4, 8, 9, 10 }), "Vector averages");
            Require(reduced.GetFloatField("intensity")[0] == 6 && reduced.GetFloatField("distance")[0] == 3 &&
                reduced.GetFloatField("channel")[0] == 100 && reduced.GetFloatField("sid")[0] == 99 &&
                reduced.GetIntField("tag")[0] == 3 && reduced.GetFieldBytes("rgb")[0] == 0, "Voxel policies");
            var x64 = new[] { 0.9999999999, 1.0000000001, double.NaN };
            byte[] coordinates = new byte[x64.Length * sizeof(double)];
            Buffer.BlockCopy(x64, 0, coordinates, 0, coordinates.Length);
            input.SetField("x", coordinates, PcdFields.Float64, 1);
            using var precise = Filter.VoxelDownSample(input, 1);
            Require(precise.GetDoubleField("x").SequenceEqual(x64.Take(2)), "Float64 boundary and NaN");
            input.RemoveField("x");
            using var noX = Filter.ExtractIndices(input, Array.Empty<int>(), negative: true);
            Require(noX.GetFloatField("sid").SequenceEqual(new float[] { 99, 55, 66 }), "Extraction without XYZ");
            Expect<ArgumentException>(() => Filter.VoxelDownSample(input, 1));
            input.Dispose();
            Expect<ObjectDisposedException>(() => Filter.ExtractIndices(input, new[] { 0 }));
            CheckRoundTrip(reduced);
            reduced.Save(path, binary: false);
            Require(File.ReadLines(path).Any(line => line.StartsWith("VIEWPOINT 1 2 3 ")), "Sensor viewpoint");
        }
        finally { File.Delete(path); }
    }

    // Optional external fixture. CI uses the generated cloud above.
    private static void TestTableScene(string path)
    {
        using var input = PcdFields.Load(path);
        using var reduced = Filter.VoxelDownSample(input, .02);
        using var selected = Filter.ExtractIndices(reduced, new[] { reduced.PointCount - 1, 0 });
        Require(reduced.PointCount > 1 && reduced.PointCount < input.PointCount &&
            input.Fields.Select(f => f.Name).SequenceEqual(reduced.Fields.Select(f => f.Name)), "Table scene fields");
        CheckRoundTrip(reduced);
        CheckRoundTrip(selected);
        using var cloud = new PointCloudXYZ();
        var x = input.GetFloatField("x");
        var y = input.GetFloatField("y");
        var z = input.GetFloatField("z");
        for (int i = 0; i < input.PointCount; ++i) cloud.Push(x[i], y[i], z[i]);
        using var decoder = new OctreePointCloudDecoder();
        using var output = new PointCloudXYZ();
        foreach (OctreeCompressionProfile profile in Enum.GetValues(typeof(OctreeCompressionProfile)))
        {
            using var encoder = new OctreePointCloudEncoder(profile);
            var key = encoder.Encode(cloud);
            decoder.Decode(key, output);
            var next = encoder.Encode(cloud, out bool independent);
            decoder.Decode(next, output);
            Require(!independent && output.Size > 0 &&
                (profile == OctreeCompressionProfile.Low || output.Size == input.PointCount), "Scene compression");
            Console.WriteLine($"{profile}: {input.PointCount * 12} XYZ bytes -> {key.Length} key, {next.Length} repeated, {output.Size} points");
        }
        Console.WriteLine($"PCD {input.PointCount} -> {reduced.PointCount} -> {selected.PointCount}, " +
            string.Join(", ", selected.Fields.Select(f => f.Name)));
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

    private static void TestOctreeCompression()
    {
        Expect<ArgumentOutOfRangeException>(() => new OctreePointCloudEncoder((OctreeCompressionProfile)99));
        using var decoder = new OctreePointCloudDecoder();
        using var input = new PointCloudXYZRGBA();
        using var output = new PointCloudXYZRGBA();
        using var xyz = new PointCloudXYZ();
        input.Push(-.25, .01, .3, 237, 115, 39, 10);
        input.Push(-.25, .01, .3, 237, 115, 39, 16);
        input.Push(.25, .01, .3, 43, 72, 225, 50);
        foreach (OctreeCompressionProfile profile in Enum.GetValues(typeof(OctreeCompressionProfile)))
        {
            using var encoder = new OctreePointCloudEncoder(profile);
            int maxError = new[] { 15, 7, 1 }[(int)profile];
            double tolerance = new[] { .00501, .00251, .000051 }[(int)profile];
            var first = encoder.Encode(input, out bool key);
            Require(key && encoder.Profile == profile, "First key frame");
            var second = encoder.Encode(input, out key);
            Require(!key, "Predictive frame");
            decoder.Reset();
            Expect<InvalidDataException>(() => decoder.Decode(second, output));
            Expect<InvalidDataException>(() => decoder.Decode(first, xyz));
            decoder.Decode(first, output);
            int expected = profile == OctreeCompressionProfile.Low ? 2 : 3;
            Require(output.Size == expected, "Voxel merging");
            foreach (var q in output.ToArray())
            {
                var p = input[q.X < 0 ? 0 : 2];
                Require(Math.Abs(p.X - q.X) < tolerance && Math.Abs(p.Y - q.Y) < tolerance &&
                    Math.Abs(p.Z - q.Z) < tolerance, "XYZ quantization " + profile);
                Require(Math.Abs(p.R - q.R) <= maxError && Math.Abs(p.G - q.G) <= maxError &&
                    Math.Abs(p.B - q.B) <= maxError && q.A == 255, "RGB quantization " + profile);
            }
            Expect<InvalidDataException>(() => decoder.Decode(Array.Empty<byte>(), output));
            Expect<InvalidDataException>(() => decoder.Decode(second.Take(second.Length - 1).ToArray(), output));
            var broken = (byte[])second.Clone();
            broken[broken.Length / 2] ^= 1;
            Expect<InvalidDataException>(() => decoder.Decode(broken, output));
            Require(output.Size == expected, "Rejected frame changed output");
            decoder.Decode(second, output);
            Expect<InvalidDataException>(() => decoder.Decode(second, output));
            for (int i = 0; i < 52; ++i)
            {
                var packet = encoder.Encode(input, out key);
                if (key) decoder.Reset();
                decoder.Decode(packet, output);
                Require(output.Size == expected, "Consecutive frame");
                if (key) break;
            }
            Require(key, "Automatic key frame");
            encoder.Reset();
            Expect<ArgumentException>(() => encoder.Encode(xyz));
            xyz.Push(double.NaN, 0, 0);
            Expect<ArgumentException>(() => encoder.Encode(xyz));
            xyz.Clear();
            var restarted = encoder.Encode(input, out key);
            Require(key, "Reset key frame");
            decoder.Decode(restarted, output);
            using var changed = new PointCloudXYZRGBA();
            changed.Push(-.25, .01, .3, 1, 2, 3, 4);
            var fewer = encoder.Encode(changed, out key);
            Require(!key, "Changed point count in predictive frame");
            decoder.Decode(fewer, output);
            Require(output.Size == 1 && output[0].R <= 1 && output[0].A == 255, "Updated colors");
            changed.Push(12, 5, 2, 55, 61, 77, 9);
            var expanded = encoder.Encode(changed, out key);
            Require(key, "Tree growth must produce an independent frame");
            decoder.Reset();
            decoder.Decode(expanded, output);
            Require(output.Size == 2, "Decode expanded volume");
            xyz.Push(1, 2, 3);
            var uncolored = encoder.Encode(xyz, out key);
            Require(key, "Changing point type");
            xyz.Clear();
            decoder.Decode(uncolored, xyz);
            Require(xyz.Size == 1 && Math.Abs(xyz[0].X - 1) < tolerance, "XYZ frame");
            xyz.Clear();
            encoder.Dispose();
            Expect<ObjectDisposedException>(() => encoder.Reset());
        }
        decoder.Dispose();
        Expect<ObjectDisposedException>(() => decoder.Reset());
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
