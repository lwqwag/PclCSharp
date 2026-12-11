using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>A point sampled from a range image.</summary>
    public readonly struct RangeImagePoint
    {
        public RangeImagePoint(float x, float y, float z, float range)
        {
            X = x;
            Y = y;
            Z = z;
            Range = range;
        }

        public float X { get; }
        public float Y { get; }
        public float Z { get; }
        public float Range { get; }
    }

    /// <summary>PCL RangeImage created from an XYZ cloud.</summary>
    public sealed class RangeImage : IDisposable
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr rangeImageCreate(
            IntPtr input, double angularResolution, double maxAngleWidth, double maxAngleHeight);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void rangeImageDestroy(IntPtr rangeImage);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int rangeImageWidth(NativeSafeHandle rangeImage);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int rangeImageHeight(NativeSafeHandle rangeImage);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern float rangeImageAngularResolution(NativeSafeHandle rangeImage);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int rangeImageCopyRanges(
            NativeSafeHandle rangeImage, [Out] float[] output, int capacity);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int rangeImageGetPoint(
            NativeSafeHandle rangeImage, int x, int y, [Out] double[] output);

        private readonly NativeSafeHandle _handle;

        private RangeImage(IntPtr handle)
        {
            _handle = new NativeSafeHandle(handle, rangeImageDestroy);
            if (_handle.IsInvalid)
                throw new InvalidOperationException("Failed to create the range image.");
        }

        public static RangeImage FromPointCloud(
            PointCloudXYZ cloud,
            double angularResolution = 0.5 * Math.PI / 180.0,
            double maxAngleWidth = 2.0 * Math.PI,
            double maxAngleHeight = Math.PI)
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            if (!(angularResolution > 0) || double.IsInfinity(angularResolution))
                throw new ArgumentOutOfRangeException(nameof(angularResolution));
            if (!(maxAngleWidth > 0) || double.IsInfinity(maxAngleWidth))
                throw new ArgumentOutOfRangeException(nameof(maxAngleWidth));
            if (!(maxAngleHeight > 0) || double.IsInfinity(maxAngleHeight))
                throw new ArgumentOutOfRangeException(nameof(maxAngleHeight));

            var handle = rangeImageCreate(
                cloud.PointCloudXYZPointer, angularResolution, maxAngleWidth, maxAngleHeight);
            GC.KeepAlive(cloud);
            if (handle == IntPtr.Zero)
                throw new InvalidOperationException("Range image creation failed.");
            return new RangeImage(handle);
        }

        public int Width
        {
            get { ThrowIfDisposed(); return rangeImageWidth(_handle); }
        }

        public int Height
        {
            get { ThrowIfDisposed(); return rangeImageHeight(_handle); }
        }

        public float AngularResolution
        {
            get { ThrowIfDisposed(); return rangeImageAngularResolution(_handle); }
        }

        /// <summary>Returns the range buffer in row-major order (Width * Height).</summary>
        public float[] GetRanges()
        {
            ThrowIfDisposed();
            var count = checked(Width * Height);
            if (count == 0)
                return Array.Empty<float>();

            var ranges = new float[count];
            var copied = rangeImageCopyRanges(_handle, ranges, ranges.Length);
            if (copied < 0)
                throw new InvalidOperationException("Failed to read the range image.");
            if (copied != ranges.Length)
                Array.Resize(ref ranges, copied);
            return ranges;
        }

        public RangeImagePoint GetPoint(int x, int y)
        {
            ThrowIfDisposed();
            var values = new double[4];
            if (rangeImageGetPoint(_handle, x, y, values) != 0)
                throw new ArgumentOutOfRangeException(nameof(x), "Range image pixel is out of bounds.");

            return new RangeImagePoint(
                (float)values[0], (float)values[1], (float)values[2], (float)values[3]);
        }

        public void Dispose()
        {
            _handle.Dispose();
        }

        private void ThrowIfDisposed()
        {
            if (_handle.IsClosed)
                throw new ObjectDisposedException(nameof(RangeImage));
        }
    }

    /// <summary>PCL Narf36 feature: position, attitude and 36 descriptor bins.</summary>
    public readonly struct Narf36
    {
        public const int DescriptorSize = 36;

        public Narf36(float x, float y, float z, float roll, float pitch, float yaw, float[] descriptor)
        {
            if (descriptor == null) throw new ArgumentNullException(nameof(descriptor));
            if (descriptor.Length != DescriptorSize)
                throw new ArgumentException("The NARF descriptor must have 36 bins.", nameof(descriptor));

            X = x; Y = y; Z = z;
            Roll = roll; Pitch = pitch; Yaw = yaw;
            Descriptor = (float[])descriptor.Clone();
        }

        public float X { get; }
        public float Y { get; }
        public float Z { get; }
        public float Roll { get; }
        public float Pitch { get; }
        public float Yaw { get; }
        public float[] Descriptor { get; }
    }
}
