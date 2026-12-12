using System;
using System.Runtime.InteropServices;

namespace PointCloudSharp
{
    /// <summary>Point cloud with per-point RGB color (PCL PointXYZRGB).</summary>
    public class PointCloudXYZRGB : IDisposable
    {
        [DllImport(PointCloudNative.Library, EntryPoint = "createXyzRgb", ExactSpelling = true)]
        public static extern IntPtr CreatePointCloud();

        [DllImport(PointCloudNative.Library, EntryPoint = "deleteXyzRgb", ExactSpelling = true)]
        public static extern void DeletePointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "countXyzRgb", ExactSpelling = true)]
        public static extern int CountPointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "getXyzRgb", ExactSpelling = true)]
        public static extern void GetPoint(IntPtr cloud, int index, [Out] double[] values);

        [DllImport(PointCloudNative.Library, EntryPoint = "setXyzRgb", ExactSpelling = true)]
        public static extern void SetPoint(
            IntPtr cloud, int index, double x, double y, double z, int red, int green, int blue);

        [DllImport(PointCloudNative.Library, EntryPoint = "pushXyzRgb", ExactSpelling = true)]
        public static extern void PushPoint(
            IntPtr cloud, double x, double y, double z, int red, int green, int blue);

        [DllImport(PointCloudNative.Library, EntryPoint = "clearXyzRgb", ExactSpelling = true)]
        public static extern void ClearPoints(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "resizeXyzRgb", ExactSpelling = true)]
        public static extern void ResizePoints(IntPtr cloud, int size);

        [DllImport(PointCloudNative.Library, EntryPoint = "loadXyzRgb", ExactSpelling = true)]
        public static extern int LoadFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "saveXyzRgb", ExactSpelling = true)]
        public static extern int SaveFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud, int binary);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertXyzToXyzRgb", ExactSpelling = true)]
        public static extern int ConvertFromXyz(IntPtr input, IntPtr output);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertXyzRgbToXyz", ExactSpelling = true)]
        public static extern int ConvertToXyz(IntPtr input, IntPtr output);

        private readonly NativeSafeHandle _handle;

        public PointCloudXYZRGB()
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
        }

        public PointCloudXYZRGB(string path)
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
            if (LoadFile(path, Handle) != 0)
            {
                _handle.Dispose();
                throw new System.IO.IOException("Failed to load the point cloud: " + path);
            }
        }

        public IntPtr PointCloudXYZRGBPointer
        {
            get { return Handle; }
        }

        public int Size
        {
            get { return CountPointCloud(Handle); }
        }

        private PointBuffer<PointXYZRGB> Points => new PointBuffer<PointXYZRGB>(_handle);

        public PointXYZRGB this[int index]
        {
            get => Points.Read(index);
            set => Points.Write(index, value);
        }

        public void Add(PointXYZRGB point) => Points.Add(point);
        public void AddRange(PointXYZRGB[] points) => Points.AddRange(points);
        public PointXYZRGB[] ToArray() => Points.ToArray(Size);
        public int CopyTo(PointXYZRGB[] destination) => Points.CopyTo(destination);

#if NET8_0_OR_GREATER
        public void AddRange(ReadOnlySpan<PointXYZRGB> points) => Points.AddRange(points);
        public int CopyTo(Span<PointXYZRGB> destination) => Points.CopyTo(destination);
#endif

        public void GetPointValues(
            int index, out double x, out double y, out double z, out byte red, out byte green, out byte blue)
        {
            var point = Points.Read(index, allowMissing: true);
            x = point.X;
            y = point.Y;
            z = point.Z;
            red = point.R;
            green = point.G;
            blue = point.B;
        }

        public void SetPointValues(
            int index, double x, double y, double z, byte red, byte green, byte blue)
        {
            SetPoint(Handle, index, x, y, z, red, green, blue);
        }

        public void Push(double x, double y, double z, byte red, byte green, byte blue)
        {
            PushPoint(Handle, x, y, z, red, green, blue);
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

        public static PointCloudXYZRGB FromXyz(PointCloudXYZ cloud)
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            var result = new PointCloudXYZRGB();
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
                throw new ObjectDisposedException(nameof(PointCloudXYZRGB));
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
