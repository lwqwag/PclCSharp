using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    public static class KdTreeSearch
    {
        /// <summary>Searches a nonempty subset and returns original cloud indices.</summary>
        public static int NearestKSearch(PointCloudXYZ cloud, int[] subset,
            double x, double y, double z, int k, out int[] indices, out float[] sqrDistances)
        {
            using (var index = new KdTreeIndex(cloud, subset))
                return index.NearestKSearch(x, y, z, k, out indices, out sqrDistances);
        }

        /// <summary>Searches a nonempty subset and returns original cloud indices.</summary>
        public static int RadiusSearch(PointCloudXYZ cloud, int[] subset,
            double x, double y, double z, double radius, int maxNeighbors, out int[] indices, out float[] sqrDistances)
        {
            using (var index = new KdTreeIndex(cloud, subset))
                return index.RadiusSearch(x, y, z, radius, maxNeighbors, out indices, out sqrDistances);
        }

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, EntryPoint = "kdtreeNearestKSearch", ExactSpelling = true)]
        private static extern int nearestKSearchNative(
            IntPtr in_pc,
            double x,
            double y,
            double z,
            int k,
            [Out] int[] outIndices,
            [Out] float[] outSqrDistances);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, EntryPoint = "kdtreeRadiusSearch", ExactSpelling = true)]
        private static extern int radiusSearchNative(
            IntPtr in_pc,
            double x,
            double y,
            double z,
            double radius,
            int maxNeighbors,
            [Out] int[] outIndices,
            [Out] float[] outSqrDistances);

        public static int NearestKSearch(
            IntPtr cloudPointer,
            double x,
            double y,
            double z,
            int k,
            out int[] indices,
            out float[] sqrDistances)
        {
            if (cloudPointer == IntPtr.Zero)
                throw new ArgumentException("cloudPointer 不能为空", nameof(cloudPointer));
            if (k <= 0)
                throw new ArgumentOutOfRangeException(nameof(k), "k 必须大于 0");

            indices = new int[k];
            sqrDistances = new float[k];

            int found = nearestKSearchNative(cloudPointer, x, y, z, k, indices, sqrDistances);
            if (found < 0) found = 0;
            if (found < k)
            {
                Array.Resize(ref indices, found);
                Array.Resize(ref sqrDistances, found);
            }

            return found;
        }

        public static int RadiusSearch(
            IntPtr cloudPointer,
            double x,
            double y,
            double z,
            double radius,
            int maxNeighbors,
            out int[] indices,
            out float[] sqrDistances)
        {
            if (cloudPointer == IntPtr.Zero)
                throw new ArgumentException("cloudPointer 不能为空", nameof(cloudPointer));
            if (radius <= 0)
                throw new ArgumentOutOfRangeException(nameof(radius), "radius 必须大于 0");
            if (maxNeighbors <= 0)
                throw new ArgumentOutOfRangeException(nameof(maxNeighbors), "maxNeighbors 必须大于 0");

            indices = new int[maxNeighbors];
            sqrDistances = new float[maxNeighbors];

            int found = radiusSearchNative(cloudPointer, x, y, z, radius, maxNeighbors, indices, sqrDistances);
            if (found < 0) found = 0;
            if (found < maxNeighbors)
            {
                Array.Resize(ref indices, found);
                Array.Resize(ref sqrDistances, found);
            }

            return found;
        }
    }
}
