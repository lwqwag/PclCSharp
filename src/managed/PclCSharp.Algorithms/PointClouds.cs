using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>Point cloud level operations that are not filters.</summary>
    public static class PointClouds
    {
        private const string PointCloudLibrary = "PclCSharp.Native.PointCloud.dll";

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudConcatenate(IntPtr first, IntPtr second, IntPtr output);

        [DllImport(PointCloudLibrary, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int concatenateXyzI(IntPtr first, IntPtr second, IntPtr output);

        [DllImport(PointCloudLibrary, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int concatenateXyzRgb(IntPtr first, IntPtr second, IntPtr output);

        [DllImport(PointCloudLibrary, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int concatenateXyzRgba(IntPtr first, IntPtr second, IntPtr output);

        [DllImport(PointCloudLibrary, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int concatenateNormal(IntPtr first, IntPtr second, IntPtr output);

        [DllImport(PointCloudLibrary, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int concatenatePointNormal(IntPtr first, IntPtr second, IntPtr output);

        /// <summary>Writes the points of <paramref name="first"/> followed by <paramref name="second"/> into <paramref name="output"/>.</summary>
        public static void Concatenate(PointCloudXYZ first, PointCloudXYZ second, PointCloudXYZ output)
        {
            var status = cloudConcatenate(
                CloudAlgorithmInterop.GetPointer(first, nameof(first)),
                CloudAlgorithmInterop.GetPointer(second, nameof(second)),
                CloudAlgorithmInterop.GetPointer(output, nameof(output)));

            GC.KeepAlive(first);
            GC.KeepAlive(second);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, nameof(Concatenate));
        }

        /// <summary>Returns a new cloud containing the points of both inputs.</summary>
        public static PointCloudXYZ Concatenate(PointCloudXYZ first, PointCloudXYZ second)
        {
            var result = new PointCloudXYZ();
            Concatenate(first, second, result);
            return result;
        }

        /// <summary>Concatenates two XYZI clouds, preserving the intensity field.</summary>
        public static void Concatenate(PointCloudXYZI first, PointCloudXYZI second, PointCloudXYZI output)
        {
            if (first == null) throw new ArgumentNullException(nameof(first));
            if (second == null) throw new ArgumentNullException(nameof(second));
            if (output == null) throw new ArgumentNullException(nameof(output));

            var status = concatenateXyzI(
                first.PointCloudXYZIPointer, second.PointCloudXYZIPointer, output.PointCloudXYZIPointer);
            GC.KeepAlive(first);
            GC.KeepAlive(second);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, nameof(Concatenate));
        }

        public static PointCloudXYZI Concatenate(PointCloudXYZI first, PointCloudXYZI second)
        {
            var result = new PointCloudXYZI();
            Concatenate(first, second, result);
            return result;
        }

        /// <summary>Concatenates two XYZRGB clouds, preserving the color fields.</summary>
        public static void Concatenate(PointCloudXYZRGB first, PointCloudXYZRGB second, PointCloudXYZRGB output)
        {
            if (first == null) throw new ArgumentNullException(nameof(first));
            if (second == null) throw new ArgumentNullException(nameof(second));
            if (output == null) throw new ArgumentNullException(nameof(output));

            var status = concatenateXyzRgb(
                first.PointCloudXYZRGBPointer, second.PointCloudXYZRGBPointer, output.PointCloudXYZRGBPointer);
            GC.KeepAlive(first);
            GC.KeepAlive(second);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, nameof(Concatenate));
        }

        public static PointCloudXYZRGB Concatenate(PointCloudXYZRGB first, PointCloudXYZRGB second)
        {
            var result = new PointCloudXYZRGB();
            Concatenate(first, second, result);
            return result;
        }

        /// <summary>Concatenates two XYZRGBA clouds, preserving the color and alpha fields.</summary>
        public static void Concatenate(PointCloudXYZRGBA first, PointCloudXYZRGBA second, PointCloudXYZRGBA output)
        {
            if (first == null) throw new ArgumentNullException(nameof(first));
            if (second == null) throw new ArgumentNullException(nameof(second));
            if (output == null) throw new ArgumentNullException(nameof(output));

            var status = concatenateXyzRgba(
                first.PointCloudXYZRGBAPointer, second.PointCloudXYZRGBAPointer, output.PointCloudXYZRGBAPointer);
            GC.KeepAlive(first);
            GC.KeepAlive(second);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, nameof(Concatenate));
        }

        public static PointCloudXYZRGBA Concatenate(PointCloudXYZRGBA first, PointCloudXYZRGBA second)
        {
            var result = new PointCloudXYZRGBA();
            Concatenate(first, second, result);
            return result;
        }

        /// <summary>Concatenates two normal clouds, preserving normals and curvature.</summary>
        public static void Concatenate(PointCloudNormal first, PointCloudNormal second, PointCloudNormal output)
        {
            if (first == null) throw new ArgumentNullException(nameof(first));
            if (second == null) throw new ArgumentNullException(nameof(second));
            if (output == null) throw new ArgumentNullException(nameof(output));

            var status = concatenateNormal(
                first.PointCloudNormalPointer, second.PointCloudNormalPointer, output.PointCloudNormalPointer);
            GC.KeepAlive(first);
            GC.KeepAlive(second);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, nameof(Concatenate));
        }

        public static PointCloudNormal Concatenate(PointCloudNormal first, PointCloudNormal second)
        {
            var result = new PointCloudNormal();
            Concatenate(first, second, result);
            return result;
        }

        /// <summary>Concatenates two point+normal clouds, preserving positions, normals and curvature.</summary>
        public static void Concatenate(
            PointCloudPointNormal first, PointCloudPointNormal second, PointCloudPointNormal output)
        {
            if (first == null) throw new ArgumentNullException(nameof(first));
            if (second == null) throw new ArgumentNullException(nameof(second));
            if (output == null) throw new ArgumentNullException(nameof(output));

            var status = concatenatePointNormal(
                first.PointCloudPointNormalPointer,
                second.PointCloudPointNormalPointer,
                output.PointCloudPointNormalPointer);
            GC.KeepAlive(first);
            GC.KeepAlive(second);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, nameof(Concatenate));
        }

        public static PointCloudPointNormal Concatenate(PointCloudPointNormal first, PointCloudPointNormal second)
        {
            var result = new PointCloudPointNormal();
            Concatenate(first, second, result);
            return result;
        }
    }
}
