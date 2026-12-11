using System;
using System.Runtime.InteropServices;

namespace PointCloudSharp
{
    /// <summary>Point cloud with per-point RGB color (PCL PointXYZRGB).</summary>
    public class PointCloudXYZRGB
    {
        [DllImport(PointCloudNative.Library, EntryPoint = "createXyzRgb", CharSet = CharSet.Auto)]
        public static extern IntPtr CreatePointCloud();

        [DllImport(PointCloudNative.Library, EntryPoint = "deleteXyzRgb", CharSet = CharSet.Auto)]
        public static extern void DeletePointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "countXyzRgb", CharSet = CharSet.Auto)]
        public static extern int CountPointCloud(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "getXyzRgb", CharSet = CharSet.Auto)]
        public static extern void GetPoint(IntPtr cloud, int index, [Out] double[] values);

        [DllImport(PointCloudNative.Library, EntryPoint = "setXyzRgb", CharSet = CharSet.Auto)]
        public static extern void SetPoint(
            IntPtr cloud, int index, double x, double y, double z, int red, int green, int blue);

        [DllImport(PointCloudNative.Library, EntryPoint = "pushXyzRgb", CharSet = CharSet.Auto)]
        public static extern void PushPoint(
            IntPtr cloud, double x, double y, double z, int red, int green, int blue);

        [DllImport(PointCloudNative.Library, EntryPoint = "clearXyzRgb", CharSet = CharSet.Auto)]
        public static extern void ClearPoints(IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "resizeXyzRgb", CharSet = CharSet.Auto)]
        public static extern void ResizePoints(IntPtr cloud, int size);

        [DllImport(PointCloudNative.Library, EntryPoint = "loadXyzRgb", CharSet = CharSet.Auto)]
        public static extern int LoadFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud);

        [DllImport(PointCloudNative.Library, EntryPoint = "saveXyzRgb", CharSet = CharSet.Auto)]
        public static extern int SaveFile([MarshalAs(UnmanagedType.LPStr)] string path, IntPtr cloud, int binary);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertXyzToXyzRgb", CharSet = CharSet.Auto)]
        public static extern int ConvertFromXyz(IntPtr input, IntPtr output);

        [DllImport(PointCloudNative.Library, EntryPoint = "convertXyzRgbToXyz", CharSet = CharSet.Auto)]
        public static extern int ConvertToXyz(IntPtr input, IntPtr output);

        private readonly IntPtr _pointer;

        public PointCloudXYZRGB()
        {
            _pointer = CreatePointCloud();
        }

        public PointCloudXYZRGB(string path)
        {
            _pointer = CreatePointCloud();
            if (LoadFile(path, _pointer) != 0)
                throw new System.IO.IOException("Failed to load the point cloud: " + path);
        }

        ~PointCloudXYZRGB()
        {
            DeletePointCloud(_pointer);
        }

        public IntPtr PointCloudXYZRGBPointer
        {
            get { return _pointer; }
        }

        public int Size
        {
            get { return CountPointCloud(_pointer); }
        }

        public void GetPointValues(
            int index, out double x, out double y, out double z, out byte red, out byte green, out byte blue)
        {
            var values = new double[6];
            GetPoint(_pointer, index, values);
            x = values[0];
            y = values[1];
            z = values[2];
            red = (byte)values[3];
            green = (byte)values[4];
            blue = (byte)values[5];
        }

        public void SetPointValues(
            int index, double x, double y, double z, byte red, byte green, byte blue)
        {
            SetPoint(_pointer, index, x, y, z, red, green, blue);
        }

        public void Push(double x, double y, double z, byte red, byte green, byte blue)
        {
            PushPoint(_pointer, x, y, z, red, green, blue);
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

        public static PointCloudXYZRGB FromXyz(PointCloudXYZ cloud)
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            var result = new PointCloudXYZRGB();
            if (ConvertFromXyz(cloud.PointCloudXYZPointer, result._pointer) != 0)
                throw new InvalidOperationException("Failed to convert the XYZ point cloud.");
            return result;
        }
    }
}
