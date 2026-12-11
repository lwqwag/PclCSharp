using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>Point cloud level operations that are not filters.</summary>
    public static class PointClouds
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudConcatenate(IntPtr first, IntPtr second, IntPtr output);

        /// <summary>Writes the points of <paramref name="first"/> followed by <paramref name="second"/> into <paramref name="output"/>.</summary>
        public static void Concatenate(PointCloudXYZ first, PointCloudXYZ second, PointCloudXYZ output)
        {
            var status = cloudConcatenate(
                CloudAlgorithmInterop.GetPointer(first, nameof(first)),
                CloudAlgorithmInterop.GetPointer(second, nameof(second)),
                CloudAlgorithmInterop.GetPointer(output, nameof(output)));

            GC.KeepAlive(first);
            GC.KeepAlive(second);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, nameof(Concatenate));
        }

        /// <summary>Returns a new cloud containing the points of both inputs.</summary>
        public static PointCloudXYZ Concatenate(PointCloudXYZ first, PointCloudXYZ second)
        {
            var result = new PointCloudXYZ();
            Concatenate(first, second, result);
            return result;
        }
    }
}
