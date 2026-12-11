using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>Applies a 4x4 row-major rigid transform to a point cloud.</summary>
    public static class Transforms
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudTransform(IntPtr input, IntPtr output, [In] float[] transform);

        /// <summary>
        /// Transforms <paramref name="input"/> into <paramref name="output"/>.
        /// <paramref name="transform"/> is row-major; the translation is at indices 3, 7 and 11.
        /// </summary>
        public static void Apply(PointCloudXYZ input, PointCloudXYZ output, float[] transform)
        {
            if (transform == null)
                throw new ArgumentNullException(nameof(transform));
            if (transform.Length != 16)
                throw new ArgumentException("A 4x4 row-major matrix with 16 elements is required.", nameof(transform));

            var status = cloudTransform(
                CloudAlgorithmInterop.GetPointer(input, nameof(input)),
                CloudAlgorithmInterop.GetPointer(output, nameof(output)),
                transform);

            GC.KeepAlive(input);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, nameof(Apply));
        }
    }
}
