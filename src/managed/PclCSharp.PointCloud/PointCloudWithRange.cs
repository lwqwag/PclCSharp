using System;
using System.Runtime.InteropServices;

namespace PointCloudSharp
{
    /// <summary>Point cloud with an additional range value per point (PCL PointWithRange).</summary>
    public class PointCloudWithRange : IDisposable
    {
        [DllImport(PointCloudNative.Library, EntryPoint = "createPointWithRange", ExactSpelling = true)]
        public static extern IntPtr CreatePointCloud();

        [DllImport(PointCloudNative.Library, EntryPoint = "deletePointWithRange", ExactSpelling = true)]
        public static extern void DeletePointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "countPointWithRange", ExactSpelling = true)]
        public static extern int CountPointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "getPointWithRange", ExactSpelling = true)]
        public static extern void GetPoint(IntPtr cloud, int index, [Out] double[] values);

        [DllImport(PointCloudNative.Library, EntryPoint = "setPointWithRange", ExactSpelling = true)]
        public static extern void SetPoint(
            IntPtr cloud, int index, double x, double y, double z, double range);

        [DllImport(PointCloudNative.Library, EntryPoint = "pushPointWithRange", ExactSpelling = true)]
        public static extern void PushPoint(
            IntPtr cloud, double x, double y, double z, double range);

        [DllImport(PointCloudNative.Library, EntryPoint = "clearPointWithRange", ExactSpelling = true)]
        public static extern void ClearPoints(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "resizePointWithRange", ExactSpelling = true)]
        public static extern void ResizePoints(IntPtr cloud, int size);

        [DllImport(PointCloudNative.Library, EntryPoint = "loadPointWithRange", ExactSpelling = true)]
        public static extern int LoadFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "savePointWithRange", ExactSpelling = true)]
        public static extern int SaveFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud, int binary);

        private readonly NativeSafeHandle _handle;

        public PointCloudWithRange()
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
        }

        public PointCloudWithRange(string path)
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
            if (LoadFile(path, Handle) != 0)
            {
                _handle.Dispose();
                throw new System.IO.IOException("Failed to load the point cloud: " + path);
            }
        }

        ~PointCloudWithRange()
        {
            Dispose(false);
        }

        public IntPtr PointCloudWithRangePointer
        {
            get { return Handle; }
        }

        public int Size
        {
            get { return CountPointCloud(Handle); }
        }

        private PointBuffer<PointWithRange> Points => new PointBuffer<PointWithRange>(_handle);

        public PointWithRange this[int index]
        {
            get => Points.Read(index);
            set => Points.Write(index, value);
        }

        public void Add(PointWithRange point) => Points.Add(point);
        public void AddRange(PointWithRange[] points) => Points.AddRange(points);
        public PointWithRange[] ToArray() => Points.ToArray(Size);
        public int CopyTo(PointWithRange[] destination) => Points.CopyTo(destination);

#if NET8_0_OR_GREATER
        public void AddRange(ReadOnlySpan<PointWithRange> points) => Points.AddRange(points);
        public int CopyTo(Span<PointWithRange> destination) => Points.CopyTo(destination);
#endif

        public void GetPointValues(int index, out double x, out double y, out double z, out double range)
        {
            var point = Points.Read(index, allowMissing: true);
            x = point.X;
            y = point.Y;
            z = point.Z;
            range = point.Range;
        }

        public void SetPointValues(int index, double x, double y, double z, double range)
        {
            SetPoint(Handle, index, x, y, z, range);
        }

        public void Push(double x, double y, double z, double range)
        {
            PushPoint(Handle, x, y, z, range);
        }

        public void Clear()
        {
            ClearPoints(Handle);
        }

        public void Resize(int size)
        {
            ResizePoints(Handle, size);
        }

        public void Save(string path, bool binary = true)
        {
            if (SaveFile(path, Handle, binary ? 1 : 0) != 0)
                throw new System.IO.IOException("Failed to save the point cloud: " + path);
        }

        public void Dispose()
        {
            Dispose(true);
            GC.SuppressFinalize(this);
        }

        private void Dispose(bool disposing)
        {
            _handle.Dispose();
        }

        private IntPtr Handle
        {
            get
            {
                if (_handle.IsClosed)
                    throw new ObjectDisposedException(nameof(PointCloudWithRange));
                return _handle.DangerousGetHandle();
            }
        }
    }
}
