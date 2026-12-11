using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>
    /// A reusable KdTree index. Build it once and issue many nearest/radius queries.
    /// The index owns a copy of the point cloud, so the source cloud may be modified or released.
    /// </summary>
    public sealed class KdTreeIndex : IDisposable
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr kdTreeIndexCreate(IntPtr cloud);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void kdTreeIndexDestroy(IntPtr index);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int kdTreeIndexNearestKSearch(
            IntPtr index, float x, float y, float z, int k, [Out] int[] indices, [Out] float[] sqrDistances);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int kdTreeIndexRadiusSearch(
            IntPtr index, float x, float y, float z, float radius, int maxNeighbors,
            [Out] int[] indices, [Out] float[] sqrDistances);

        private IntPtr _handle;
        private bool _disposed;

        public KdTreeIndex(PointCloudXYZ cloud)
        {
            if (cloud == null)
                throw new ArgumentNullException(nameof(cloud));

            _handle = kdTreeIndexCreate(CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud)));
            GC.KeepAlive(cloud);
            if (_handle == IntPtr.Zero)
                throw new InvalidOperationException("Failed to build the kd-tree index.");
        }

        public int NearestKSearch(double x, double y, double z, int k, out int[] indices, out float[] sqrDistances)
        {
            ThrowIfDisposed();
            ValidatePoint(x, y, z);
            if (k <= 0)
                throw new ArgumentOutOfRangeException(nameof(k));

            indices = new int[k];
            sqrDistances = new float[k];

            var found = kdTreeIndexNearestKSearch(_handle, (float)x, (float)y, (float)z, k, indices, sqrDistances);
            if (found < 0)
                throw new InvalidOperationException("The kd-tree nearest-neighbor search failed.");

            if (found < k)
            {
                Array.Resize(ref indices, found);
                Array.Resize(ref sqrDistances, found);
            }

            return found;
        }

        public int RadiusSearch(
            double x, double y, double z, double radius, int maxNeighbors, out int[] indices, out float[] sqrDistances)
        {
            ThrowIfDisposed();
            ValidatePoint(x, y, z);
            if (!(radius > 0) || double.IsInfinity(radius))
                throw new ArgumentOutOfRangeException(nameof(radius));
            if (maxNeighbors <= 0)
                throw new ArgumentOutOfRangeException(nameof(maxNeighbors));

            indices = new int[maxNeighbors];
            sqrDistances = new float[maxNeighbors];

            var found = kdTreeIndexRadiusSearch(
                _handle, (float)x, (float)y, (float)z, (float)radius, maxNeighbors, indices, sqrDistances);
            if (found < 0)
                throw new InvalidOperationException("The kd-tree radius search failed.");

            if (found < maxNeighbors)
            {
                Array.Resize(ref indices, found);
                Array.Resize(ref sqrDistances, found);
            }

            return found;
        }

        public void Dispose()
        {
            Dispose(true);
            GC.SuppressFinalize(this);
        }

        ~KdTreeIndex()
        {
            Dispose(false);
        }

        private void Dispose(bool disposing)
        {
            if (_handle != IntPtr.Zero)
            {
                kdTreeIndexDestroy(_handle);
                _handle = IntPtr.Zero;
            }
            _disposed = true;
        }

        private void ThrowIfDisposed()
        {
            if (_disposed)
                throw new ObjectDisposedException(nameof(KdTreeIndex));
        }

        private static void ValidatePoint(double x, double y, double z)
        {
            if (double.IsNaN(x) || double.IsInfinity(x) ||
                double.IsNaN(y) || double.IsInfinity(y) ||
                double.IsNaN(z) || double.IsInfinity(z))
                throw new ArgumentOutOfRangeException(nameof(x), "The query point must be finite.");
        }
    }

    /// <summary>
    /// A reusable octree index. Build it once and issue nearest, radius or voxel queries.
    /// The index owns a copy of the point cloud.
    /// </summary>
    public sealed class OctreeIndex : IDisposable
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr octreeIndexCreate(IntPtr cloud, float resolution);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void octreeIndexDestroy(IntPtr index);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int octreeIndexNearestKSearch(
            IntPtr index, float x, float y, float z, int k, [Out] int[] indices, [Out] float[] sqrDistances);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int octreeIndexRadiusSearch(
            IntPtr index, float x, float y, float z, float radius, int maxNeighbors,
            [Out] int[] indices, [Out] float[] sqrDistances);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int octreeIndexVoxelSearch(
            IntPtr index, float x, float y, float z, int[] indices, int capacity);

        private IntPtr _handle;
        private bool _disposed;

        public OctreeIndex(PointCloudXYZ cloud, double resolution)
        {
            if (cloud == null)
                throw new ArgumentNullException(nameof(cloud));
            if (!(resolution > 0) || double.IsInfinity(resolution))
                throw new ArgumentOutOfRangeException(nameof(resolution));

            _handle = octreeIndexCreate(
                CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud)), (float)resolution);
            GC.KeepAlive(cloud);
            if (_handle == IntPtr.Zero)
                throw new InvalidOperationException("Failed to build the octree index.");
        }

        public int NearestKSearch(double x, double y, double z, int k, out int[] indices, out float[] sqrDistances)
        {
            ThrowIfDisposed();
            ValidatePoint(x, y, z);
            if (k <= 0)
                throw new ArgumentOutOfRangeException(nameof(k));

            indices = new int[k];
            sqrDistances = new float[k];

            var found = octreeIndexNearestKSearch(_handle, (float)x, (float)y, (float)z, k, indices, sqrDistances);
            if (found < 0)
                throw new InvalidOperationException("The octree nearest-neighbor search failed.");

            if (found < k)
            {
                Array.Resize(ref indices, found);
                Array.Resize(ref sqrDistances, found);
            }

            return found;
        }

        public int RadiusSearch(
            double x, double y, double z, double radius, int maxNeighbors, out int[] indices, out float[] sqrDistances)
        {
            ThrowIfDisposed();
            ValidatePoint(x, y, z);
            if (!(radius > 0) || double.IsInfinity(radius))
                throw new ArgumentOutOfRangeException(nameof(radius));
            if (maxNeighbors <= 0)
                throw new ArgumentOutOfRangeException(nameof(maxNeighbors));

            indices = new int[maxNeighbors];
            sqrDistances = new float[maxNeighbors];

            var found = octreeIndexRadiusSearch(
                _handle, (float)x, (float)y, (float)z, (float)radius, maxNeighbors, indices, sqrDistances);
            if (found < 0)
                throw new InvalidOperationException("The octree radius search failed.");

            if (found < maxNeighbors)
            {
                Array.Resize(ref indices, found);
                Array.Resize(ref sqrDistances, found);
            }

            return found;
        }

        /// <summary>Returns the points that share the query point's voxel.</summary>
        public int[] VoxelSearch(double x, double y, double z)
        {
            ThrowIfDisposed();
            ValidatePoint(x, y, z);

            var count = octreeIndexVoxelSearch(_handle, (float)x, (float)y, (float)z, null, 0);
            if (count < 0)
                throw new InvalidOperationException("The octree voxel search failed.");
            if (count == 0)
                return Array.Empty<int>();

            var result = new int[count];
            var copied = octreeIndexVoxelSearch(_handle, (float)x, (float)y, (float)z, result, count);
            if (copied < 0)
                throw new InvalidOperationException("The octree voxel search failed.");
            if (copied != count)
                Array.Resize(ref result, copied);

            return result;
        }

        public void Dispose()
        {
            Dispose(true);
            GC.SuppressFinalize(this);
        }

        ~OctreeIndex()
        {
            Dispose(false);
        }

        private void Dispose(bool disposing)
        {
            if (_handle != IntPtr.Zero)
            {
                octreeIndexDestroy(_handle);
                _handle = IntPtr.Zero;
            }
            _disposed = true;
        }

        private void ThrowIfDisposed()
        {
            if (_disposed)
                throw new ObjectDisposedException(nameof(OctreeIndex));
        }

        private static void ValidatePoint(double x, double y, double z)
        {
            if (double.IsNaN(x) || double.IsInfinity(x) ||
                double.IsNaN(y) || double.IsInfinity(y) ||
                double.IsNaN(z) || double.IsInfinity(z))
                throw new ArgumentOutOfRangeException(nameof(x), "The query point must be finite.");
        }
    }
}
