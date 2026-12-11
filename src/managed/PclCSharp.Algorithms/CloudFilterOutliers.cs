using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>Outlier removal filters with negative (inverted) output support.</summary>
    public partial class Filter
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void staFilterEx(
            IntPtr input, int neighborCount, float stdDevMultiplier, int negative, IntPtr output);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void radiusFilterEx(
            IntPtr input, double radius, int minNeighbors, int negative, IntPtr output);

        /// <summary>
        /// Statistical outlier removal. When <paramref name="negative"/> is true the
        /// discarded points are written to <paramref name="output"/>.
        /// </summary>
        public static void StatisticalOutlierRemoval(
            PointCloudXYZ input, PointCloudXYZ output, int meanK, float stdDevMultiplier, bool negative = false)
        {
            if (meanK <= 0)
                throw new ArgumentOutOfRangeException(nameof(meanK));
            if (!(stdDevMultiplier > 0) || float.IsInfinity(stdDevMultiplier))
                throw new ArgumentOutOfRangeException(nameof(stdDevMultiplier));

            staFilterEx(
                CloudAlgorithmInterop.GetPointer(input, nameof(input)),
                meanK,
                stdDevMultiplier,
                negative ? 1 : 0,
                CloudAlgorithmInterop.GetPointer(output, nameof(output)));

            GC.KeepAlive(input);
            GC.KeepAlive(output);
        }

        /// <summary>
        /// Radius outlier removal. When <paramref name="negative"/> is true the
        /// discarded points are written to <paramref name="output"/>.
        /// </summary>
        public static void RadiusOutlierRemoval(
            PointCloudXYZ input, PointCloudXYZ output, double radius, int minNeighbors, bool negative = false)
        {
            if (!(radius > 0) || double.IsInfinity(radius))
                throw new ArgumentOutOfRangeException(nameof(radius));
            if (minNeighbors < 1)
                throw new ArgumentOutOfRangeException(nameof(minNeighbors));

            radiusFilterEx(
                CloudAlgorithmInterop.GetPointer(input, nameof(input)),
                radius,
                minNeighbors,
                negative ? 1 : 0,
                CloudAlgorithmInterop.GetPointer(output, nameof(output)));

            GC.KeepAlive(input);
            GC.KeepAlive(output);
        }
    }
}
