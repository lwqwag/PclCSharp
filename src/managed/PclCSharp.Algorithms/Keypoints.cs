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
    }
}
