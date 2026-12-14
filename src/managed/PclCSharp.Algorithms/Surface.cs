using System;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;
using PointCloudSharp;

namespace PclCSharp
{
    public static class Surface
    {
        private sealed class HullFacesHandle : SafeHandleZeroOrMinusOneIsInvalid
        {
            private HullFacesHandle() : base(true) { }

            protected override bool ReleaseHandle()
            {
                cloudFreeHullFaces(handle);
                return true;
            }
        }

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudReconstructHull(IntPtr input, IntPtr output, int dimension, double alpha,
            out HullFacesHandle faces);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void cloudFreeHullFaces(IntPtr faces);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudHullFaceSize(HullFacesHandle faces, int index);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudCopyHullFace(HullFacesHandle faces, int index, [Out] int[] output, int count);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudMovingLeastSquares(IntPtr input, IntPtr output, double radius, int polynomialOrder);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudMovingLeastSquaresWithNormals(
            IntPtr input, IntPtr output, double radius, int polynomialOrder);

        /// <summary>Writes convex hull vertices and returns polygon indices into the resulting cloud.</summary>
        /// <param name="dimension">2 for planar data, 3 for volumetric data, or 0 to let PCL determine the dimension.</param>
        public static int[][] ConvexHull(PointCloudXYZ input, PointCloudXYZ vertices, int dimension = 0)
        {
            return ReconstructHull(input, vertices, dimension, 0, nameof(ConvexHull));
        }

        /// <summary>Writes alpha-shape vertices and returns polygon indices into the resulting cloud.</summary>
        public static int[][] ConcaveHull(PointCloudXYZ input, PointCloudXYZ vertices, double alpha, int dimension = 0)
        {
            CloudAlgorithmInterop.Positive(alpha, nameof(alpha));
            return ReconstructHull(input, vertices, dimension, alpha, nameof(ConcaveHull));
        }

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr meshGreedyProjection(
            IntPtr input, IntPtr normals, double searchRadius, double mu, int maxNeighbors,
            double maxSurfaceAngle, double minAngle, double maxAngle, int normalConsistency);

        public static PolygonMesh GreedyProjectionTriangulation(
            PointCloudXYZ input, PointCloudNormal normals,
            double searchRadius, double mu = 2.5, int maxNearestNeighbors = 100,
            double maximumSurfaceAngle = Math.PI / 4.0,
            double minimumAngle = Math.PI / 18.0,
            double maximumAngle = 2.0 * Math.PI / 3.0,
            bool normalConsistency = true)
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            if (normals == null) throw new ArgumentNullException(nameof(normals));
            if (input.Size != normals.Size)
                throw new ArgumentException("The normals must match the input cloud.", nameof(normals));
            if (!(searchRadius > 0) || double.IsInfinity(searchRadius))
                throw new ArgumentOutOfRangeException(nameof(searchRadius));
            if (!(mu > 0) || double.IsInfinity(mu))
                throw new ArgumentOutOfRangeException(nameof(mu));
            if (maxNearestNeighbors <= 0)
                throw new ArgumentOutOfRangeException(nameof(maxNearestNeighbors));
            if (!(maximumSurfaceAngle > 0) || !(minimumAngle >= 0) || !(maximumAngle > minimumAngle))
                throw new ArgumentOutOfRangeException(nameof(maximumSurfaceAngle));

            var handle = meshGreedyProjection(
                input.PointCloudXYZPointer, normals.PointCloudNormalPointer,
                searchRadius, mu, maxNearestNeighbors, maximumSurfaceAngle,
                minimumAngle, maximumAngle, normalConsistency ? 1 : 0);
            GC.KeepAlive(input);
            GC.KeepAlive(normals);
            if (handle == IntPtr.Zero)
                throw new InvalidOperationException("Greedy projection triangulation failed.");
            return new PolygonMesh(handle);
        }

        /// <summary>Smooths an XYZ point cloud by projecting points onto local fitted surfaces.</summary>
        public enum BSplineCurveMethod
        {
            Pdm = 0,
            Tdm = 1,
            Sdm = 2,
            Apdm = 3,
            Asdm = 4
        }

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr meshFitBSplineSurface(
            IntPtr input, int order, int refinement, int iterations, int meshResolution,
            double interiorSmoothness, double interiorWeight,
            double boundarySmoothness, double boundaryWeight);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr meshFitTrimmedBSplineSurface(
            IntPtr input, int order, int refinement, int iterations, int meshResolution,
            double interiorSmoothness, double interiorWeight,
            double boundarySmoothness, double boundaryWeight);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int surfaceFitBSplineCurve2D(
            IntPtr input, int order, int controlPoints, int method, double smoothness,
            double rScale, int samples, [Out] float[] output, int capacity);

        public static PolygonMesh FitBSplineSurface(
            PointCloudXYZ input,
            int order = 3, int refinement = 5, int iterations = 10, int meshResolution = 256,
            double interiorSmoothness = 0.2, double interiorWeight = 1.0,
            double boundarySmoothness = 0.2, double boundaryWeight = 0.0)
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            if (order < 2) throw new ArgumentOutOfRangeException(nameof(order));
            if (refinement < 0) throw new ArgumentOutOfRangeException(nameof(refinement));
            if (iterations < 0) throw new ArgumentOutOfRangeException(nameof(iterations));
            if (meshResolution < 2) throw new ArgumentOutOfRangeException(nameof(meshResolution));
            if (interiorSmoothness < 0 || interiorWeight < 0 ||
                boundarySmoothness < 0 || boundaryWeight < 0)
                throw new ArgumentOutOfRangeException(nameof(interiorSmoothness));

            var handle = meshFitBSplineSurface(
                input.PointCloudXYZPointer, order, refinement, iterations, meshResolution,
                interiorSmoothness, interiorWeight, boundarySmoothness, boundaryWeight);
            GC.KeepAlive(input);
            if (handle == IntPtr.Zero)
                throw new InvalidOperationException("B-spline surface fitting failed.");
            return new PolygonMesh(handle);
        }

        public static PolygonMesh FitTrimmedBSplineSurface(
            PointCloudXYZ input,
            int order = 3, int refinement = 5, int iterations = 10, int meshResolution = 256,
            double interiorSmoothness = 0.2, double interiorWeight = 1.0,
            double boundarySmoothness = 0.2, double boundaryWeight = 0.0)
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            if (order < 2) throw new ArgumentOutOfRangeException(nameof(order));
            if (refinement < 0) throw new ArgumentOutOfRangeException(nameof(refinement));
            if (iterations < 0) throw new ArgumentOutOfRangeException(nameof(iterations));
            if (meshResolution < 2) throw new ArgumentOutOfRangeException(nameof(meshResolution));
            if (interiorSmoothness < 0 || interiorWeight < 0 ||
                boundarySmoothness < 0 || boundaryWeight < 0)
                throw new ArgumentOutOfRangeException(nameof(interiorSmoothness));

            var handle = meshFitTrimmedBSplineSurface(
                input.PointCloudXYZPointer, order, refinement, iterations, meshResolution,
                interiorSmoothness, interiorWeight, boundarySmoothness, boundaryWeight);
            GC.KeepAlive(input);
            if (handle == IntPtr.Zero)
                throw new InvalidOperationException("Trimmed B-spline surface fitting failed.");
            return new PolygonMesh(handle);
        }

        public static PointCloudXYZ FitBSplineCurve2D(
            PointCloudXYZ input,
            BSplineCurveMethod method = BSplineCurveMethod.Sdm,
            int order = 3, int controlPoints = 10,
            double smoothness = 0.000001, double rScale = 1.0, int samples = 8)
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            if (order < 2) throw new ArgumentOutOfRangeException(nameof(order));
            if (controlPoints <= 0) throw new ArgumentOutOfRangeException(nameof(controlPoints));
            if (smoothness < 0) throw new ArgumentOutOfRangeException(nameof(smoothness));
            if (!(rScale > 0)) throw new ArgumentOutOfRangeException(nameof(rScale));
            if (samples <= 0) throw new ArgumentOutOfRangeException(nameof(samples));

            var probe = Array.Empty<float>();
            var required = surfaceFitBSplineCurve2D(
                input.PointCloudXYZPointer, order, controlPoints, (int)method,
                smoothness, rScale, samples, probe, 0);
            GC.KeepAlive(input);
            if (required == 0)
                return new PointCloudXYZ();
            if (required < 0)
                required = -required;

            var values = new float[required];
            var count = surfaceFitBSplineCurve2D(
                input.PointCloudXYZPointer, order, controlPoints, (int)method,
                smoothness, rScale, samples, values, values.Length);
            GC.KeepAlive(input);
            if (count < 0)
                throw new InvalidOperationException("B-spline curve fitting failed.");

            var output = new PointCloudXYZ();
            for (var i = 0; i < count; ++i)
                output.Push(values[i * 3], values[i * 3 + 1], values[i * 3 + 2]);
            return output;
        }

        public static void MovingLeastSquares(PointCloudXYZ input, PointCloudXYZ output, double radius,
            int polynomialOrder = 2)
        {
            ValidateMls(radius, polynomialOrder);
            CloudAlgorithmInterop.Apply(input, output,
                (source, result) => cloudMovingLeastSquares(source, result, radius, polynomialOrder),
                nameof(MovingLeastSquares));
        }

        /// <summary>Writes smoothed positions, normals and curvature from a single MLS fit.</summary>
        /// <remarks>Points with fewer than three neighbors including the point itself are skipped.
        /// Use the output positions with the output normals. Normal signs are not oriented consistently.</remarks>
        public static void MovingLeastSquares(PointCloudXYZ input, PointCloudPointNormal output, double radius,
            int polynomialOrder = 2)
        {
            ValidateMls(radius, polynomialOrder);
            if (output == null) throw new ArgumentNullException(nameof(output));
            int status = cloudMovingLeastSquaresWithNormals(CloudAlgorithmInterop.GetPointer(input, nameof(input)),
                output.PointCloudPointNormalPointer, radius, polynomialOrder);
            GC.KeepAlive(input);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, nameof(MovingLeastSquares));
        }

        private static void ValidateMls(double radius, int polynomialOrder)
        {
            CloudAlgorithmInterop.Positive(radius, nameof(radius));
            // PCL computes (order + 1) * (order + 2) using a signed int.
            if (polynomialOrder < 1 || polynomialOrder > 46339)
                throw new ArgumentOutOfRangeException(nameof(polynomialOrder));
        }

        private static int[][] ReconstructHull(PointCloudXYZ input, PointCloudXYZ vertices, int dimension, double alpha,
            string name)
        {
            if (dimension != 0 && dimension != 2 && dimension != 3)
                throw new ArgumentOutOfRangeException(nameof(dimension));
            var faceCount = cloudReconstructHull(CloudAlgorithmInterop.GetPointer(input, nameof(input)),
                CloudAlgorithmInterop.GetPointer(vertices, nameof(vertices)), dimension, alpha, out var faces);
            GC.KeepAlive(input);
            GC.KeepAlive(vertices);
            using (faces)
            {
                CloudAlgorithmInterop.CheckStatus(faceCount, name);
                var polygons = new int[faceCount][];
                for (int i = 0; i < polygons.Length; ++i)
                {
                    int vertexCount = cloudHullFaceSize(faces, i);
                    CloudAlgorithmInterop.CheckStatus(vertexCount, name);
                    var polygon = new int[vertexCount];
                    int status = cloudCopyHullFace(faces, i, polygon, polygon.Length);
                    CloudAlgorithmInterop.CheckStatus(status, name);
                    polygons[i] = polygon;
                }
                return polygons;
            }
        }
    }
}
