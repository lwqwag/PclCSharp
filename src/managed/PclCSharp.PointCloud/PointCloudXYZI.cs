using System;
using System.Runtime.InteropServices;

namespace PointCloudSharp
{
    /// <summary>Point cloud with an intensity scalar per point (PCL PointXYZI).</summary>
    public class PointCloudXYZI
    {
        [DllImport(PointCloudNative.Library, EntryPoint = "createXyzI", CharSet = CharSet.Auto)]
        public static extern IntPtr CreatePointCloud();

        [DllImport(PointCloudNative.Library, EntryPoint = "deleteXyzI", CharSet = CharSet.Auto)]
        public static extern void DeletePointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "countXyzI", CharSet = CharSet.Auto)]
        public static extern int CountPointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "getXyzI", CharSet = CharSet.Auto)]
        public static extern void GetPoint(IntPtr cloud, int index, [Out] double[] values);

        [DllImport(PointCloudNative.Library, EntryPoint = "setXyzI", CharSet = CharSet.Auto)]
        public static extern void SetPoint(IntPtr cloud, int index, double x, double y, double z, double intensity);

        [DllImport(PointCloudNative.Library, EntryPoint = "pushXyzI", CharSet = CharSet.Auto)]
        public static extern void PushPoint(IntPtr cloud, double x, double y, double z, double intensity);

        [DllImport(PointCloudNative.Library, EntryPoint = "clearXyzI", CharSet = CharSet.Auto)]
        public static extern void ClearPoints(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "resizeXyzI", CharSet = CharSet.Auto)]
        public static extern void ResizePoints(IntPtr cloud, int size);

        [DllImport(PointCloudNative.Library, EntryPoint = "loadXyzI", CharSet = CharSet.Auto)]
        public static extern int LoadFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "saveXyzI", CharSet = CharSet.Auto)]
        public static extern int SaveFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud, int binary);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertXyzToXyzI", CharSet = CharSet.Auto)]
        public static extern int ConvertFromXyz(IntPtr input, IntPtr output);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertXyzIToXyz", CharSet = CharSet.Auto)]
        public static extern int ConvertToXyz(IntPtr input, IntPtr output);

        private readonly IntPtr _pointer;

        public PointCloudXYZI()
        {
            _pointer = CreatePointCloud();
        }

        public PointCloudXYZI(string path)
        {
            _pointer = CreatePointCloud();
            if (LoadFile(path, _pointer) != 0)
                throw new System.IO.IOException("Failed to load the point cloud: " + path);
        }

        ~PointCloudXYZI()
        {
            DeletePointCloud(_pointer);
        }

        public IntPtr PointCloudXYZIPointer
        {
            get { return _pointer; }
        }

        public int Size
        {
            get { return CountPointCloud(_pointer); }
        }

        public void GetPointValues(int index, out double x, out double y, out double z, out double intensity)
        {
            var values = new double[4];
            GetPoint(_pointer, index, values);
            x = values[0];
            y = values[1];
            z = values[2];
            intensity = values[3];
        }

        public void SetPointValues(int index, double x, double y, double z, double intensity)
        {
            SetPoint(_pointer, index, x, y, z, intensity);
        }

        public void Push(double x, double y, double z, double intensity)
        {
            PushPoint(_pointer, x, y, z, intensity);
        }

        public void Clear()
        {
            ClearPoints(_pointer);
        }

        public void Resize(int size)
        {
            ResizePoints(_pointer, size);
        }

        public void Save(string path, bool binary = true)
        {
            if (SaveFile(path, _pointer, binary ? 1 : 0) != 0)
                throw new System.IO.IOException("Failed to save the point cloud: " + path);
        }

        public PointCloudXYZ ToXyz()
        {
            var result = new PointCloudXYZ();
            if (ConvertToXyz(_pointer, result.PointCloudXYZPointer) != 0)
                throw new InvalidOperationException("Failed to convert the point cloud to XYZ.");
            return result;
        }

        public static PointCloudXYZI FromXyz(PointCloudXYZ cloud)
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            var result = new PointCloudXYZI();
            if (ConvertFromXyz(cloud.PointCloudXYZPointer, result._pointer) != 0)
                throw new InvalidOperationException("Failed to convert the XYZ point cloud.");
            return result;
        }
    }
}
