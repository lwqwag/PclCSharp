using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    public readonly struct PointNormal
    {
        public PointNormal(float x, float y, float z, float curvature)
        {
            X = x;
            Y = y;
            Z = z;
            Curvature = curvature;
        }

        public float X { get; }
        public float Y { get; }
        public float Z { get; }
        public float Curvature { get; }
    }

    /// <summary>PCL local reference frame: three axis vectors stored row-major.</summary>
    public readonly struct ReferenceFrame
    {
        public ReferenceFrame(
            float xAxisX, float xAxisY, float xAxisZ,
            float yAxisX, float yAxisY, float yAxisZ,
            float zAxisX, float zAxisY, float zAxisZ)
        {
            XAxisX = xAxisX; XAxisY = xAxisY; XAxisZ = xAxisZ;
            YAxisX = yAxisX; YAxisY = yAxisY; YAxisZ = yAxisZ;
            ZAxisX = zAxisX; ZAxisY = zAxisY; ZAxisZ = zAxisZ;
        }

        public float XAxisX { get; }
        public float XAxisY { get; }
        public float XAxisZ { get; }
        public float YAxisX { get; }
        public float YAxisY { get; }
        public float YAxisZ { get; }
        public float ZAxisX { get; }
        public float ZAxisY { get; }
        public float ZAxisZ { get; }
    }

    public static class Features
    {
        public const int FpfhBinCount = 33;
        public const int PfhBinCount = 125;
        public const int ShotBinCount = 352;

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudEstimateNormals(IntPtr input, double radius, [Out] float[] output, int count);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudEstimateNormalsKSearch(IntPtr input, int k, IntPtr output);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudEstimateFpfh(IntPtr input, double normalRadius, double featureRadius,
            [Out] float[] output, int count);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudEstimateNormalsIndices(
            IntPtr input, double radius, [In] int[] indices, int indexCount,
            [Out] float[] output, int outputCount);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudComputePfh(
            IntPtr input, IntPtr normals, double radius, [Out] float[] output, int count);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudEstimateNormalsIntegral(
            IntPtr input, double maxDepthChangeFactor, double normalSmoothingSize,
            int depthDependent, [Out] float[] output, int count);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudComputeKeypointFeatures(IntPtr input, IntPtr normals, double radius,
            [In] int[] indices, int count, [Out] float[] frames, [Out] float[] descriptors);

        /// <summary>Estimates a normal and curvature for each point, in input order.</summary>
        /// <remarks>PCL returns NaN components where a neighborhood cannot define a normal.</remarks>
        public static PointNormal[] EstimateNormals(PointCloudXYZ cloud, double radius)
        {
            CloudAlgorithmInterop.Positive(radius, nameof(radius));
            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            var count = cloud.Size;
            var values = new float[checked(count * 4)];
            var status = cloudEstimateNormals(input, radius, values, count);
            GC.KeepAlive(cloud);
            CloudAlgorithmInterop.CheckStatus(status, nameof(EstimateNormals));

            return ToPointNormals(values, count);
        }

        /// <summary>Estimates normals and curvature using k nearest neighbors, including the query point.</summary>
        public static PointNormal[] EstimateNormalsKSearch(PointCloudXYZ cloud, int k)
        {
            using (var normals = EstimateNormalCloudKSearch(cloud, k))
                return normals.ToPointNormals();
        }

        /// <summary>Estimates a normal cloud in input order. Requires 3 to Size neighbors.</summary>
        public static PointCloudNormal EstimateNormalCloudKSearch(PointCloudXYZ cloud, int k)
        {
            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            if (k < 3 || k > cloud.Size) throw new ArgumentOutOfRangeException(nameof(k));
            var result = new PointCloudNormal();
            try
            {
                int status = cloudEstimateNormalsKSearch(input, k, result.PointCloudNormalPointer);
                GC.KeepAlive(cloud);
                CloudAlgorithmInterop.CheckStatus(status, nameof(EstimateNormalCloudKSearch));
                return result;
            }
            catch
            {
                result.Dispose();
                throw;
            }
        }

        /// <summary>Estimates normals only for the given zero-based point indices, in the same order.</summary>
        public static PointNormal[] EstimateNormals(PointCloudXYZ cloud, double radius, int[] indices)
        {
            CloudAlgorithmInterop.Positive(radius, nameof(radius));
            if (indices == null) throw new ArgumentNullException(nameof(indices));
            if (indices.Length == 0) return Array.Empty<PointNormal>();

            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            var count = cloud.Size;
            foreach (var index in indices)
            {
                if (index < 0 || index >= count)
                    throw new ArgumentOutOfRangeException(nameof(indices), "Normal index is outside the cloud.");
            }

            var values = new float[checked(indices.Length * 4)];
            var status = cloudEstimateNormalsIndices(
                input, radius, indices, indices.Length, values, values.Length);
            GC.KeepAlive(cloud);
            CloudAlgorithmInterop.CheckStatus(status, nameof(EstimateNormals));
            return ToPointNormals(values, indices.Length);
        }

        /// <summary>Estimates normals from an organized cloud using PCL's integral image normal estimation.</summary>
        public static PointNormal[] EstimateNormalsIntegral(
            PointCloudXYZ cloud, double maxDepthChangeFactor = 0.02,
            double normalSmoothingSize = 10.0, bool depthDependentSmoothing = true)
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            if (cloud.Width <= 1 || cloud.Height <= 1)
                throw new ArgumentException("An organized cloud (Width and Height greater than 1) is required.", nameof(cloud));
            if (!(maxDepthChangeFactor > 0) || double.IsInfinity(maxDepthChangeFactor))
                throw new ArgumentOutOfRangeException(nameof(maxDepthChangeFactor));
            if (!(normalSmoothingSize >= 2) || double.IsInfinity(normalSmoothingSize))
                throw new ArgumentOutOfRangeException(nameof(normalSmoothingSize));

            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            var count = cloud.Size;
            var values = new float[checked(count * 4)];
            var status = cloudEstimateNormalsIntegral(
                input, maxDepthChangeFactor, normalSmoothingSize, depthDependentSmoothing ? 1 : 0, values, count);
            GC.KeepAlive(cloud);
            CloudAlgorithmInterop.CheckStatus(status, nameof(EstimateNormalsIntegral));
            return ToPointNormals(values, count);
        }

        /// <summary>Computes a 125-bin PFH descriptor per point from an existing normal cloud.</summary>
        public static float[] ComputePfh(PointCloudXYZ cloud, PointCloudNormal normals, double radius)
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            if (normals == null) throw new ArgumentNullException(nameof(normals));
            CloudAlgorithmInterop.Positive(radius, nameof(radius));
            if (normals.Size != cloud.Size)
                throw new ArgumentException("The normal cloud must have the same size as the input cloud.", nameof(normals));

            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            var count = cloud.Size;
            var descriptors = new float[checked(count * PfhBinCount)];
            var status = cloudComputePfh(input, normals.PointCloudNormalPointer, radius, descriptors, count);
            GC.KeepAlive(cloud);
            GC.KeepAlive(normals);
            CloudAlgorithmInterop.CheckStatus(status, nameof(ComputePfh));
            return descriptors;
        }

        /// <summary>Computes PFH descriptors from the values returned by EstimateNormals.</summary>
        public static float[] ComputePfh(PointCloudXYZ cloud, PointNormal[] normals, double radius)
        {
            if (normals == null) throw new ArgumentNullException(nameof(normals));
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            if (normals.Length != cloud.Size)
                throw new ArgumentException("The normals must have one entry per point.", nameof(normals));

            using (var normalCloud = normals.ToPointCloudNormal())
            {
                return ComputePfh(cloud, normalCloud, radius);
            }
        }

        /// <summary>Computes BOARD reference frames for the full cloud.</summary>
        public static ReferenceFrame[] ComputeBoardReferenceFrames(PointCloudXYZ cloud, PointCloudNormal normals, double radius)
            => ComputeLocalFeatures(cloud, normals, radius, null, true, false, out _);

        /// <summary>Computes BOARD in index order with the full cloud as search surface.</summary>
        public static ReferenceFrame[] ComputeBoardReferenceFrames(
            PointCloudXYZ cloud, PointCloudNormal normals, double radius, int[] indices)
            => ComputeLocalFeatures(cloud, normals, radius, indices ?? throw new ArgumentNullException(nameof(indices)),
                true, false, out _);

        /// <summary>Computes a 352-bin SHOT descriptor per point using BOARD reference frames.</summary>
        public static float[] ComputeShot352(PointCloudXYZ cloud, PointCloudNormal normals, double radius)
        {
            ComputeLocalFeatures(cloud, normals, radius, null, false, true, out var descriptors);
            return descriptors;
        }

        /// <summary>Computes SHOT rows in index order with the full cloud as search surface.</summary>
        public static float[] ComputeShot352(PointCloudXYZ cloud, PointCloudNormal normals, double radius, int[] indices)
        {
            ComputeLocalFeatures(cloud, normals, radius, indices ?? throw new ArgumentNullException(nameof(indices)),
                false, true, out var descriptors);
            return descriptors;
        }

        /// <summary>Returns SHOT descriptors and the BOARD frames used for them, in index order.</summary>
        public static float[] ComputeShot352(PointCloudXYZ cloud, PointCloudNormal normals, double radius,
            int[] indices, out ReferenceFrame[] frames)
        {
            frames = ComputeLocalFeatures(cloud, normals, radius, indices ?? throw new ArgumentNullException(nameof(indices)),
                true, true, out var descriptors);
            return descriptors;
        }

        private static ReferenceFrame[] ComputeLocalFeatures(PointCloudXYZ cloud, PointCloudNormal normals,
            double radius, int[] indices, bool returnFrames, bool returnShot, out float[] descriptors)
        {
            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            if (normals == null) throw new ArgumentNullException(nameof(normals));
            CloudAlgorithmInterop.Positive(radius, nameof(radius));
            int size = cloud.Size;
            if (normals.Size != size)
                throw new ArgumentException("Provide one normal per full-cloud point.", nameof(normals));
            if (indices != null)
                foreach (int i in indices)
                    if (i < 0 || i >= size) throw new ArgumentOutOfRangeException(nameof(indices));
            int count = indices?.Length ?? size;
            descriptors = returnShot ? new float[checked(count * ShotBinCount)] : null;
            if (count == 0) return Array.Empty<ReferenceFrame>();
            var values = returnFrames ? new float[checked(count * 9)] : null;
            int status = cloudComputeKeypointFeatures(input, normals.PointCloudNormalPointer, radius, indices,
                count, values, descriptors);
            GC.KeepAlive(cloud);
            GC.KeepAlive(normals);
            CloudAlgorithmInterop.CheckStatus(status, returnShot ? nameof(ComputeShot352) : nameof(ComputeBoardReferenceFrames));
            if (!returnFrames) return Array.Empty<ReferenceFrame>();

            var frames = new ReferenceFrame[count];
            for (var i = 0; i < count; ++i)
            {
                var offset = i * 9;
                frames[i] = new ReferenceFrame(
                    values[offset], values[offset + 1], values[offset + 2],
                    values[offset + 3], values[offset + 4], values[offset + 5],
                    values[offset + 6], values[offset + 7], values[offset + 8]);
            }
            return frames;
        }

        private static PointNormal[] ToPointNormals(float[] values, int count)
        {
            var normals = new PointNormal[count];
            for (int point = 0; point < count; ++point)
            {
                int offset = point * 4;
                normals[point] = new PointNormal(
                    values[offset], values[offset + 1], values[offset + 2], values[offset + 3]);
            }
            return normals;
        }

        /// <summary>Estimates normals and returns them as a normal cloud.</summary>
        public static PointCloudNormal EstimateNormalCloud(PointCloudXYZ cloud, double radius)
        {
            return EstimateNormals(cloud, radius).ToPointCloudNormal();
        }

        /// <summary>Estimates normals and returns them combined with the source positions.</summary>
        public static PointCloudPointNormal EstimatePointNormalCloud(PointCloudXYZ cloud, double radius)
        {
            using (var normals = EstimateNormalCloud(cloud, radius))
            {
                return PointCloudPointNormal.FromXyzAndNormals(cloud, normals);
            }
        }

        /// <summary>Computes 33 FPFH bins per point, packed consecutively in input order.</summary>
        /// <remarks>Use a normal radius that produces finite normals at every point.</remarks>
        public static float[] ComputeFpfh(PointCloudXYZ cloud, double normalRadius, double featureRadius)
        {
            CloudAlgorithmInterop.Positive(normalRadius, nameof(normalRadius));
            CloudAlgorithmInterop.Positive(featureRadius, nameof(featureRadius));
            if (featureRadius <= normalRadius)
                throw new ArgumentOutOfRangeException(nameof(featureRadius), "The FPFH radius must exceed the normal radius.");

            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            var count = cloud.Size;
            var descriptors = new float[checked(count * FpfhBinCount)];
            var status = cloudEstimateFpfh(input, normalRadius, featureRadius, descriptors, count);
            GC.KeepAlive(cloud);
            CloudAlgorithmInterop.CheckStatus(status, nameof(ComputeFpfh));
            return descriptors;
        }
    }
}
