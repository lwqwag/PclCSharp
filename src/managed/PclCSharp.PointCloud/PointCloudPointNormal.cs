using System;
using System.Runtime.InteropServices;

namespace PointCloudSharp
{
    /// <summary>Point cloud with position, normal and curvature (PCL PointNormal).</summary>
    public class PointCloudPointNormal : IDisposable
    {
        [DllImport(PointCloudNative.Library, EntryPoint = "createPointNormal", ExactSpelling = true)]
        public static extern IntPtr CreatePointCloud();

        [DllImport(PointCloudNative.Library, EntryPoint = "deletePointNormal", ExactSpelling = true)]
        public static extern void DeletePointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "countPointNormal", ExactSpelling = true)]
        public static extern int CountPointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "getPointNormal", ExactSpelling = true)]
        public static extern void GetPoint(IntPtr cloud, int index, [Out] double[] values);

        [DllImport(PointCloudNative.Library, EntryPoint = "setPointNormal", ExactSpelling = true)]
        public static extern void SetPoint(
            IntPtr cloud, int index, double x, double y, double z,
            double normalX, double normalY, double normalZ, double curvature);

        [DllImport(PointCloudNative.Library, EntryPoint = "pushPointNormal", ExactSpelling = true)]
        public static extern void PushPoint(
            IntPtr cloud, double x, double y, double z,
            double normalX, double normalY, double normalZ, double curvature);

        [DllImport(PointCloudNative.Library, EntryPoint = "clearPointNormal", ExactSpelling = true)]
        public static extern void ClearPoints(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "resizePointNormal", ExactSpelling = true)]
        public static extern void ResizePoints(IntPtr cloud, int size);

        [DllImport(PointCloudNative.Library, EntryPoint = "loadPointNormal", ExactSpelling = true)]
        public static extern int LoadFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "savePointNormal", ExactSpelling = true)]
        public static extern int SaveFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud, int binary);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertXyzAndNormalToPointNormal", ExactSpelling = true)]
        public static extern int ConvertFromXyzAndNormals(IntPtr xyz, IntPtr normals, IntPtr output);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertPointNormalToXyz", ExactSpelling = true)]
        public static extern int ConvertToXyz(IntPtr input, IntPtr output);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertPointNormalToNormal", ExactSpelling = true)]
        public static extern int ConvertToNormal(IntPtr input, IntPtr output);

        private readonly NativeSafeHandle _handle;

        public PointCloudPointNormal()
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
        }

        public PointCloudPointNormal(string path)
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
            if (LoadFile(path, Handle) != 0)
            {
                _handle.Dispose();
                throw new System.IO.IOException("Failed to load the point+normal cloud: " + path);
            }
        }

        public IntPtr PointCloudPointNormalPointer
        {
            get { return Handle; }
        }

        public int Size
        {
            get { return CountPointCloud(Handle); }
        }

        private PointBuffer<PointXYZNormal> Points => new PointBuffer<PointXYZNormal>(_handle);

        public PointXYZNormal this[int index]
        {
            get => Points.Read(index);
            set => Points.Write(index, value);
        }

        public void Add(PointXYZNormal point) => Points.Add(point);
        public void AddRange(PointXYZNormal[] points) => Points.AddRange(points);
        public PointXYZNormal[] ToArray() => Points.ToArray(Size);
        public int CopyTo(PointXYZNormal[] destination) => Points.CopyTo(destination);

#if NET8_0_OR_GREATER
        public void AddRange(ReadOnlySpan<PointXYZNormal> points) => Points.AddRange(points);
        public int CopyTo(Span<PointXYZNormal> destination) => Points.CopyTo(destination);
#endif

        public void GetPointValues(
            int index,
            out double x, out double y, out double z,
            out double normalX, out double normalY, out double normalZ, out double curvature)
        {
            var point = Points.Read(index, allowMissing: true);
            x = point.X;
            y = point.Y;
            z = point.Z;
            normalX = point.NormalX;
            normalY = point.NormalY;
            normalZ = point.NormalZ;
            curvature = point.Curvature;
        }

        public void SetPointValues(
            int index, double x, double y, double z,
            double normalX, double normalY, double normalZ, double curvature)
        {
            SetPoint(Handle, index, x, y, z, normalX, normalY, normalZ, curvature);
        }

        public void Push(
            double x, double y, double z,
            double normalX, double normalY, double normalZ, double curvature)
        {
            PushPoint(Handle, x, y, z, normalX, normalY, normalZ, curvature);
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
                throw new System.IO.IOException("Failed to save the point+normal cloud: " + path);
        }

        /// <summary>Returns the positions as a new XYZ cloud.</summary>
        public PointCloudXYZ ToXyz()
        {
            var result = new PointCloudXYZ();
            if (ConvertToXyz(Handle, result.PointCloudXYZPointer) != 0)
                throw new InvalidOperationException("Failed to convert the point+normal cloud to XYZ.");
            return result;
        }

        /// <summary>Returns the normals as a new normal cloud.</summary>
        public PointCloudNormal GetNormals()
        {
            var result = new PointCloudNormal();
            if (ConvertToNormal(Handle, result.PointCloudNormalPointer) != 0)
                throw new InvalidOperationException("Failed to convert the point+normal cloud to normals.");
            return result;
        }

        /// <summary>Combines an XYZ cloud and a normal cloud with matching sizes.</summary>
        public static PointCloudPointNormal FromXyzAndNormals(PointCloudXYZ xyz, PointCloudNormal normals)
        {
            if (xyz == null) throw new ArgumentNullException(nameof(xyz));
            if (normals == null) throw new ArgumentNullException(nameof(normals));

            var result = new PointCloudPointNormal();
            if (ConvertFromXyzAndNormals(xyz.PointCloudXYZPointer, normals.PointCloudNormalPointer, result.Handle) != 0)
            {
                result.Dispose();
                throw new ArgumentException("The XYZ and normal clouds must have the same size.");
            }
            return result;
        }

        public void Dispose()
        {
            _handle.Dispose();
        }

        private void ThrowIfDisposed()
        {
            if (_handle.IsClosed)
                throw new ObjectDisposedException(nameof(PointCloudPointNormal));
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
