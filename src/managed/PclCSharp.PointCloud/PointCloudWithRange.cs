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

        private readonly NativeSafeHandle _handle;

        public PointCloudWithRange()
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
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

        public void GetPointValues(int index, out double x, out double y, out double z, out double range)
        {
            var values = new double[4];
            GetPoint(Handle, index, values);
            x = values[0];
            y = values[1];
            z = values[2];
            range = values[3];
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
