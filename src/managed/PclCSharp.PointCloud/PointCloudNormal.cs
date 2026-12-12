using System;
using System.Runtime.InteropServices;

namespace PointCloudSharp
{
    /// <summary>Per-point normal cloud (PCL Normal: normal_x/y/z plus curvature).</summary>
    public class PointCloudNormal : IDisposable
    {
        [DllImport(PointCloudNative.Library, EntryPoint = "createNormal", ExactSpelling = true)]
        public static extern IntPtr CreatePointCloud();

        [DllImport(PointCloudNative.Library, EntryPoint = "deleteNormal", ExactSpelling = true)]
        public static extern void DeletePointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "countNormal", ExactSpelling = true)]
        public static extern int CountPointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "getNormal", ExactSpelling = true)]
        public static extern void GetPoint(IntPtr cloud, int index, [Out] double[] values);

        [DllImport(PointCloudNative.Library, EntryPoint = "setNormal", ExactSpelling = true)]
        public static extern void SetPoint(
            IntPtr cloud, int index, double normalX, double normalY, double normalZ, double curvature);

        [DllImport(PointCloudNative.Library, EntryPoint = "pushNormal", ExactSpelling = true)]
        public static extern void PushPoint(
            IntPtr cloud, double normalX, double normalY, double normalZ, double curvature);

        [DllImport(PointCloudNative.Library, EntryPoint = "clearNormal", ExactSpelling = true)]
        public static extern void ClearPoints(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "resizeNormal", ExactSpelling = true)]
        public static extern void ResizePoints(IntPtr cloud, int size);

        [DllImport(PointCloudNative.Library, EntryPoint = "importNormals", ExactSpelling = true)]
        public static extern int ImportNormalValues(IntPtr cloud, [In] float[] values, int count);

        [DllImport(PointCloudNative.Library, EntryPoint = "exportNormals", ExactSpelling = true)]
        public static extern int ExportNormalValues(IntPtr cloud, [Out] float[] values, int capacity);

        [DllImport(PointCloudNative.Library, EntryPoint = "loadNormal", ExactSpelling = true)]
        public static extern int LoadFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "saveNormal", ExactSpelling = true)]
        public static extern int SaveFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud, int binary);

        private readonly NativeSafeHandle _handle;

        public PointCloudNormal()
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
        }

        public PointCloudNormal(string path)
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
            if (LoadFile(path, Handle) != 0)
            {
                _handle.Dispose();
                throw new System.IO.IOException("Failed to load the normal cloud: " + path);
            }
        }

        public IntPtr PointCloudNormalPointer
        {
            get { return Handle; }
        }

        public int Size
        {
            get { return CountPointCloud(Handle); }
        }

        private PointBuffer<Normal> Points => new PointBuffer<Normal>(_handle);

        public Normal this[int index]
        {
            get => Points.Read(index);
            set => Points.Write(index, value);
        }

        public void Add(Normal point) => Points.Add(point);
        public void AddRange(Normal[] points) => Points.AddRange(points);
        public Normal[] ToArray() => Points.ToArray(Size);
        public int CopyTo(Normal[] destination) => Points.CopyTo(destination);

#if NET8_0_OR_GREATER
        public void AddRange(ReadOnlySpan<Normal> points) => Points.AddRange(points);
        public int CopyTo(Span<Normal> destination) => Points.CopyTo(destination);
#endif

        public void GetPointValues(
            int index, out double normalX, out double normalY, out double normalZ, out double curvature)
        {
            var point = Points.Read(index, allowMissing: true);
            normalX = point.NormalX;
            normalY = point.NormalY;
            normalZ = point.NormalZ;
            curvature = point.Curvature;
        }

        public void SetPointValues(
            int index, double normalX, double normalY, double normalZ, double curvature)
        {
            SetPoint(Handle, index, normalX, normalY, normalZ, curvature);
        }

        public void Push(double normalX, double normalY, double normalZ, double curvature)
        {
            PushPoint(Handle, normalX, normalY, normalZ, curvature);
        }

        public void Clear()
        {
            ClearPoints(Handle);
        }

        public void Resize(int size)
        {
            ResizePoints(Handle, size);
        }

        /// <summary>Replaces the cloud with values laid out as normal_x, normal_y, normal_z, curvature per point.</summary>
        public void ImportFrom(float[] values)
        {
            if (values == null) throw new ArgumentNullException(nameof(values));
            if (values.Length % 4 != 0)
                throw new ArgumentException("The normal buffer length must be a multiple of 4.", nameof(values));

            if (ImportNormalValues(Handle, values, values.Length / 4) != 0)
                throw new InvalidOperationException("Failed to import the normal values.");
        }

        /// <summary>Exports the cloud as normal_x, normal_y, normal_z, curvature per point.</summary>
        public float[] ExportToFloatArray()
        {
            var count = Size;
            var values = new float[checked(count * 4)];
            if (count == 0)
                return values;

            var copied = ExportNormalValues(Handle, values, count);
            if (copied < 0)
                throw new InvalidOperationException("Failed to export the normal values.");
            if (copied != count)
                Array.Resize(ref values, copied * 4);
            return values;
        }

        public void Save(string path, bool binary = true)
        {
            if (SaveFile(path, Handle, binary ? 1 : 0) != 0)
                throw new System.IO.IOException("Failed to save the normal cloud: " + path);
        }

        public void Dispose()
        {
            _handle.Dispose();
        }

        private void ThrowIfDisposed()
        {
            if (_handle.IsClosed)
                throw new ObjectDisposedException(nameof(PointCloudNormal));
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
