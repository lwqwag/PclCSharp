using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>Compares successive XYZ frames on a fixed-resolution voxel grid anchored at the origin.</summary>
    public sealed class OctreePointCloudChangeDetector : IDisposable
    {
        [DllImport(CloudAlgorithmInterop.Library, ExactSpelling = true)]
        private static extern IntPtr octreeChangeCreate(double resolution);
        [DllImport(CloudAlgorithmInterop.Library, ExactSpelling = true)]
        private static extern void octreeChangeDestroy(IntPtr detector);
        [DllImport(CloudAlgorithmInterop.Library, ExactSpelling = true)]
        private static extern int octreeChangeReset(NativeSafeHandle detector);
        [DllImport(CloudAlgorithmInterop.Library, ExactSpelling = true)]
        private static extern int octreeChangeUpdate(NativeSafeHandle detector, IntPtr input,
            int minPointsPerVoxel, [Out] int[] indices, int capacity);

        private readonly NativeSafeHandle handle;
        private readonly object sync = new object();

        public OctreePointCloudChangeDetector(double resolution)
        {
            CloudAlgorithmInterop.Positive(resolution, nameof(resolution));
            handle = new NativeSafeHandle(octreeChangeCreate(resolution), octreeChangeDestroy);
            if (handle.IsInvalid) throw new InvalidOperationException("Cannot create the octree change detector.");
            Resolution = resolution;
        }

        public double Resolution { get; }

        /// <summary>Returns sorted current-frame indices in newly occupied voxels, then keeps a snapshot of the frame.</summary>
        /// <remarks>The first frame after construction or Reset establishes a baseline and returns no indices.
        /// The minimum count filters results only. All occupied voxels enter the next baseline.</remarks>
        public int[] Update(PointCloudXYZ frame, int minPointsPerVoxel = 1)
        {
            if (minPointsPerVoxel <= 0) throw new ArgumentOutOfRangeException(nameof(minPointsPerVoxel));
            lock (sync)
            {
                ThrowIfDisposed();
                var input = CloudAlgorithmInterop.GetPointer(frame, nameof(frame));
                var indices = new int[frame.Size];
                int count = octreeChangeUpdate(handle, input, minPointsPerVoxel, indices, indices.Length);
                GC.KeepAlive(frame);
                if (count == -1)
                    throw new ArgumentException("Use finite coordinates within the octree range for this resolution.", nameof(frame));
                CloudAlgorithmInterop.CheckStatus(count, nameof(OctreePointCloudChangeDetector));
                if (count == 0) return Array.Empty<int>();
                if (count != indices.Length) Array.Resize(ref indices, count);
                return indices;
            }
        }

        /// <summary>Discards the previous frame while keeping the resolution.</summary>
        public void Reset()
        {
            lock (sync)
            {
                ThrowIfDisposed();
                CloudAlgorithmInterop.CheckStatus(octreeChangeReset(handle), nameof(Reset));
            }
        }

        public void Dispose()
        {
            lock (sync) handle.Dispose();
        }

        private void ThrowIfDisposed()
        {
            if (handle.IsClosed) throw new ObjectDisposedException(nameof(OctreePointCloudChangeDetector));
        }
    }
}
