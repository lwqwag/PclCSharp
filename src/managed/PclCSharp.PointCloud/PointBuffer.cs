using System;
using System.Runtime.InteropServices;

namespace PointCloudSharp
{
    // Values and operations are shared with PointBuffer.cpp.
    internal enum PointKind { XYZ, XYZI, XYZRGB, XYZRGBA, XYZNormal, Normal, WithRange }
    internal enum PointOperation { Read, Write, Append, CopyTo }

    internal static class PointBufferNative
    {
        [DllImport(PointCloudNative.Library, ExactSpelling = true)]
        internal static extern unsafe int pointCloudTransfer(NativeSafeHandle cloud, PointKind kind,
            PointOperation operation, int index, void* buffer, int count, int stride);
    }

    // Pointers are borrowed only for the duration of a synchronous call. Passing
    // SafeHandle directly keeps the cloud alive until the native call returns.
    internal readonly unsafe struct PointBuffer<T> where T : unmanaged
    {
        private static readonly PointKind Kind = GetKind();
        private readonly NativeSafeHandle handle;

        internal PointBuffer(NativeSafeHandle handle) => this.handle = handle;

        private static PointKind GetKind()
        {
            if (typeof(T) == typeof(PointXYZ)) return PointKind.XYZ;
            if (typeof(T) == typeof(PointXYZI)) return PointKind.XYZI;
            if (typeof(T) == typeof(PointXYZRGB)) return PointKind.XYZRGB;
            if (typeof(T) == typeof(PointXYZRGBA)) return PointKind.XYZRGBA;
            if (typeof(T) == typeof(PointXYZNormal)) return PointKind.XYZNormal;
            if (typeof(T) == typeof(Normal)) return PointKind.Normal;
            if (typeof(T) == typeof(PointWithRange)) return PointKind.WithRange;
            throw new NotSupportedException(typeof(T).Name);
        }

        private int Transfer(PointOperation operation, T* data, int count, int index = 0, bool allowMissing = false)
        {
            int result = PointBufferNative.pointCloudTransfer(handle, Kind, operation, index, data, count, sizeof(T));
            switch (result)
            {
                case -1:
                    if (allowMissing) return 0; // Legacy GetPointValues supplied a zeroed array.
                    throw new ArgumentOutOfRangeException(nameof(index));
                case -2: throw new ArgumentException("Destination is shorter than the point cloud.", "destination");
                case -4: throw new OverflowException("The point count exceeds Int32.MaxValue.");
                default:
                    if (result < 0) throw new InvalidOperationException("Native point buffer transfer failed.");
                    return result;
            }
        }

        internal T Read(int index, bool allowMissing = false)
        {
            T point = default;
            Transfer(PointOperation.Read, &point, 1, index, allowMissing);
            return point;
        }

        internal void Write(int index, T point) => Transfer(PointOperation.Write, &point, 1, index);
        internal void Add(T point) => Transfer(PointOperation.Append, &point, 1);

        internal T[] ToArray(int size)
        {
            var points = size == 0 ? Array.Empty<T>() : new T[size];
            if (CopyTo(points) != size) throw new InvalidOperationException("Point count changed during the copy.");
            return points;
        }

        internal int CopyTo(T[] destination)
        {
            if (destination == null) throw new ArgumentNullException(nameof(destination));
            fixed (T* data = destination)
                return Transfer(PointOperation.CopyTo, data, destination.Length);
        }

        internal void AddRange(T[] points)
        {
            if (points == null) throw new ArgumentNullException(nameof(points));
            fixed (T* data = points)
                Transfer(PointOperation.Append, data, points.Length);
        }

#if NET8_0_OR_GREATER
        internal int CopyTo(Span<T> destination)
        {
            fixed (T* data = destination)
                return Transfer(PointOperation.CopyTo, data, destination.Length);
        }

        internal void AddRange(ReadOnlySpan<T> points)
        {
            fixed (T* data = points)
                Transfer(PointOperation.Append, data, points.Length);
        }
#endif
    }
}
