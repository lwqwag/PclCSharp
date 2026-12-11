using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    public static class Keypoints
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudDetectIssKeypoints(IntPtr input, IntPtr output, double salientRadius,
            double nonMaxRadius, double threshold21, double threshold32, int minNeighbors);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudUniformSampling(IntPtr input, double radius, IntPtr output);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudUniformSamplingIndices(
            IntPtr input, double radius, [Out] int[] indices, int capacity);

        /// <summary>Detects Intrinsic Shape Signatures (ISS) keypoints in an XYZ point cloud.</summary>
        public static void DetectIss(PointCloudXYZ input, PointCloudXYZ output, double salientRadius,
            double nonMaxRadius, double threshold21 = 0.975, double threshold32 = 0.975, int minNeighbors = 5)
        {
            CloudAlgorithmInterop.Positive(salientRadius, nameof(salientRadius));
            CloudAlgorithmInterop.Positive(nonMaxRadius, nameof(nonMaxRadius));
            if (!(threshold21 > 0 && threshold21 <= 1))
                throw new ArgumentOutOfRangeException(nameof(threshold21));
            if (!(threshold32 > 0 && threshold32 <= 1))
                throw new ArgumentOutOfRangeException(nameof(threshold32));
            if (minNeighbors < 3)
                throw new ArgumentOutOfRangeException(nameof(minNeighbors));

            CloudAlgorithmInterop.Apply(input, output, (source, result) => cloudDetectIssKeypoints(
                source, result, salientRadius, nonMaxRadius, threshold21, threshold32, minNeighbors), nameof(DetectIss));
        }

        /// <summary>Samples points with PCL UniformSampling and returns the representative cloud.</summary>
        public static PointCloudXYZ UniformSampling(PointCloudXYZ input, double radius)
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            CloudAlgorithmInterop.Positive(radius, nameof(radius));
            if (double.IsInfinity(radius))
                throw new ArgumentOutOfRangeException(nameof(radius));

            var result = new PointCloudXYZ();
            var status = cloudUniformSampling(
                input.PointCloudXYZPointer, radius, result.PointCloudXYZPointer);
            GC.KeepAlive(input);
            GC.KeepAlive(result);
            CloudAlgorithmInterop.CheckStatus(status, nameof(UniformSampling));
            return result;
        }

        /// <summary>Samples points with PCL UniformSampling and returns the selected source indices.</summary>
        public static int[] UniformSamplingIndices(PointCloudXYZ input, double radius)
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            CloudAlgorithmInterop.Positive(radius, nameof(radius));
            if (double.IsInfinity(radius))
                throw new ArgumentOutOfRangeException(nameof(radius));

            var size = input.Size;
            if (size == 0)
                return Array.Empty<int>();

            var indices = new int[size];
            var count = cloudUniformSamplingIndices(
                input.PointCloudXYZPointer, radius, indices, indices.Length);
            GC.KeepAlive(input);
            if (count < 0)
                throw new InvalidOperationException("Uniform sampling failed.");
            if (count != indices.Length)
                Array.Resize(ref indices, count);
            return indices;
        }
    }
}
