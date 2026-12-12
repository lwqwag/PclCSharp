using System;
using System.Runtime.InteropServices;

namespace PointCloudSharp
{
    /// <summary>Point cloud with an intensity scalar per point (PCL PointXYZI).</summary>
    public class PointCloudXYZI : IDisposable
    {
        [DllImport(PointCloudNative.Library, EntryPoint = "createXyzI", ExactSpelling = true)]
        public static extern IntPtr CreatePointCloud();

        [DllImport(PointCloudNative.Library, EntryPoint = "deleteXyzI", ExactSpelling = true)]
        public static extern void DeletePointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "countXyzI", ExactSpelling = true)]
        public static extern int CountPointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "getXyzI", ExactSpelling = true)]
        public static extern void GetPoint(IntPtr cloud, int index, [Out] double[] values);

        [DllImport(PointCloudNative.Library, EntryPoint = "setXyzI", ExactSpelling = true)]
        public static extern void SetPoint(IntPtr cloud, int index, double x, double y, double z, double intensity);

        [DllImport(PointCloudNative.Library, EntryPoint = "pushXyzI", ExactSpelling = true)]
        public static extern void PushPoint(IntPtr cloud, double x, double y, double z, double intensity);

        [DllImport(PointCloudNative.Library, EntryPoint = "clearXyzI", ExactSpelling = true)]
        public static extern void ClearPoints(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "resizeXyzI", ExactSpelling = true)]
        public static extern void ResizePoints(IntPtr cloud, int size);

        [DllImport(PointCloudNative.Library, EntryPoint = "loadXyzI", ExactSpelling = true)]
        public static extern int LoadFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "saveXyzI", ExactSpelling = true)]
        public static extern int SaveFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud, int binary);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertXyzToXyzI", ExactSpelling = true)]
        public static extern int ConvertFromXyz(IntPtr input, IntPtr output);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertXyzIToXyz", ExactSpelling = true)]
        public static extern int ConvertToXyz(IntPtr input, IntPtr output);

        private readonly NativeSafeHandle _handle;

        public PointCloudXYZI()
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
        }

        public PointCloudXYZI(string path)
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
            if (LoadFile(path, Handle) != 0)
            {
                _handle.Dispose();
                throw new System.IO.IOException("Failed to load the point cloud: " + path);
            }
        }

        public IntPtr PointCloudXYZIPointer
        {
            get { return Handle; }
        }

        public int Size
        {
            get { return CountPointCloud(Handle); }
        }

        private PointBuffer<PointXYZI> Points => new PointBuffer<PointXYZI>(_handle);

        public PointXYZI this[int index]
        {
            get => Points.Read(index);
            set => Points.Write(index, value);
        }

        public void Add(PointXYZI point) => Points.Add(point);
        public void AddRange(PointXYZI[] points) => Points.AddRange(points);
        public PointXYZI[] ToArray() => Points.ToArray(Size);
        public int CopyTo(PointXYZI[] destination) => Points.CopyTo(destination);

#if NET8_0_OR_GREATER
        public void AddRange(ReadOnlySpan<PointXYZI> points) => Points.AddRange(points);
        public int CopyTo(Span<PointXYZI> destination) => Points.CopyTo(destination);
#endif

        public void GetPointValues(int index, out double x, out double y, out double z, out double intensity)
        {
            var point = Points.Read(index, allowMissing: true);
            x = point.X;
            y = point.Y;
            z = point.Z;
            intensity = point.Intensity;
        }

        public void SetPointValues(int index, double x, double y, double z, double intensity)
        {
            SetPoint(Handle, index, x, y, z, intensity);
        }

        public void Push(double x, double y, double z, double intensity)
        {
            PushPoint(Handle, x, y, z, intensity);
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

        public PointCloudXYZ ToXyz()
        {
            var result = new PointCloudXYZ();
            if (ConvertToXyz(Handle, result.PointCloudXYZPointer) != 0)
                throw new InvalidOperationException("Failed to convert the point cloud to XYZ.");
            return result;
        }

        public static PointCloudXYZI FromXyz(PointCloudXYZ cloud)
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            var result = new PointCloudXYZI();
            if (ConvertFromXyz(cloud.PointCloudXYZPointer, result.Handle) != 0)
                throw new InvalidOperationException("Failed to convert the XYZ point cloud.");
            return result;
        }
        public void Dispose()
        {
            _handle.Dispose();
        }

        private void ThrowIfDisposed()
        {
            if (_handle.IsClosed)
                throw new ObjectDisposedException(nameof(PointCloudXYZI));
        }

        private IntPtr Handle
        {
            get
            {
                ThrowIfDisposed();
                return _handle.DangerousGetHandle();
            }
        }

    }
}
