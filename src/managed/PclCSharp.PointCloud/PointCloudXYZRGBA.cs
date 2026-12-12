using System;
using System.Runtime.InteropServices;

namespace PointCloudSharp
{
    /// <summary>Point cloud with per-point RGBA color (PCL PointXYZRGBA).</summary>
    public class PointCloudXYZRGBA : IDisposable
    {
        [DllImport(PointCloudNative.Library, EntryPoint = "createXyzRgba", ExactSpelling = true)]
        public static extern IntPtr CreatePointCloud();

        [DllImport(PointCloudNative.Library, EntryPoint = "deleteXyzRgba", ExactSpelling = true)]
        public static extern void DeletePointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "countXyzRgba", ExactSpelling = true)]
        public static extern int CountPointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "getXyzRgba", ExactSpelling = true)]
        public static extern void GetPoint(IntPtr cloud, int index, [Out] double[] values);

        [DllImport(PointCloudNative.Library, EntryPoint = "setXyzRgba", ExactSpelling = true)]
        public static extern void SetPoint(
            IntPtr cloud, int index, double x, double y, double z,
            int red, int green, int blue, int alpha);

        [DllImport(PointCloudNative.Library, EntryPoint = "pushXyzRgba", ExactSpelling = true)]
        public static extern void PushPoint(
            IntPtr cloud, double x, double y, double z,
            int red, int green, int blue, int alpha);

        [DllImport(PointCloudNative.Library, EntryPoint = "clearXyzRgba", ExactSpelling = true)]
        public static extern void ClearPoints(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "resizeXyzRgba", ExactSpelling = true)]
        public static extern void ResizePoints(IntPtr cloud, int size);

        [DllImport(PointCloudNative.Library, EntryPoint = "loadXyzRgba", ExactSpelling = true)]
        public static extern int LoadFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "saveXyzRgba", ExactSpelling = true)]
        public static extern int SaveFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud, int binary);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertXyzToXyzRgba", ExactSpelling = true)]
        public static extern int ConvertFromXyz(IntPtr input, IntPtr output);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertXyzRgbaToXyz", ExactSpelling = true)]
        public static extern int ConvertToXyz(IntPtr input, IntPtr output);

        private readonly NativeSafeHandle _handle;

        public PointCloudXYZRGBA()
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
        }

        public PointCloudXYZRGBA(string path)
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
            if (LoadFile(path, Handle) != 0)
            {
                _handle.Dispose();
                throw new System.IO.IOException("Failed to load the point cloud: " + path);
            }
        }

        public IntPtr PointCloudXYZRGBAPointer
        {
            get { return Handle; }
        }

        public int Size
        {
            get { return CountPointCloud(Handle); }
        }

        private PointBuffer<PointXYZRGBA> Points => new PointBuffer<PointXYZRGBA>(_handle);

        public PointXYZRGBA this[int index]
        {
            get => Points.Read(index);
            set => Points.Write(index, value);
        }

        public void Add(PointXYZRGBA point) => Points.Add(point);
        public void AddRange(PointXYZRGBA[] points) => Points.AddRange(points);
        public PointXYZRGBA[] ToArray() => Points.ToArray(Size);
        public int CopyTo(PointXYZRGBA[] destination) => Points.CopyTo(destination);

#if NET8_0_OR_GREATER
        public void AddRange(ReadOnlySpan<PointXYZRGBA> points) => Points.AddRange(points);
        public int CopyTo(Span<PointXYZRGBA> destination) => Points.CopyTo(destination);
#endif

        public void GetPointValues(
            int index, out double x, out double y, out double z,
            out byte red, out byte green, out byte blue, out byte alpha)
        {
            var point = Points.Read(index, allowMissing: true);
            x = point.X;
            y = point.Y;
            z = point.Z;
            red = point.R;
            green = point.G;
            blue = point.B;
            alpha = point.A;
        }

        public void SetPointValues(
            int index, double x, double y, double z,
            byte red, byte green, byte blue, byte alpha)
        {
            SetPoint(Handle, index, x, y, z, red, green, blue, alpha);
        }

        public void Push(double x, double y, double z, byte red, byte green, byte blue, byte alpha)
        {
            PushPoint(Handle, x, y, z, red, green, blue, alpha);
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

        public static PointCloudXYZRGBA FromXyz(PointCloudXYZ cloud)
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            var result = new PointCloudXYZRGBA();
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
                throw new ObjectDisposedException(nameof(PointCloudXYZRGBA));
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
