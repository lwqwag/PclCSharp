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
        private static extern IntPtr rangeImageCreateFromPose(
            IntPtr input, [In] float[] sensorPose, double angularResolution, double maxAngleWidth, double maxAngleHeight);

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
            => Create(cloud, null, angularResolution, maxAngleWidth, maxAngleHeight);

        /// <summary>Creates a range image from a row-major, rigid 4x4 sensor-to-cloud pose.</summary>
        /// <remarks>The sensor axes point right, down and forward. Pixel positions use the input cloud frame.</remarks>
        public static RangeImage FromPointCloud(
            PointCloudXYZ cloud, float[] sensorPose,
            double angularResolution = 0.5 * Math.PI / 180.0,
            double maxAngleWidth = 2.0 * Math.PI,
            double maxAngleHeight = Math.PI)
        {
            ValidateSensorPose(sensorPose);
            return Create(cloud, sensorPose, angularResolution, maxAngleWidth, maxAngleHeight);
        }

        private static RangeImage Create(PointCloudXYZ cloud, float[] sensorPose,
            double angularResolution, double maxAngleWidth, double maxAngleHeight)
        {
            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            CloudAlgorithmInterop.Positive(angularResolution, nameof(angularResolution));
            CloudAlgorithmInterop.Positive(maxAngleWidth, nameof(maxAngleWidth));
            CloudAlgorithmInterop.Positive(maxAngleHeight, nameof(maxAngleHeight));

            var handle = sensorPose == null
                ? rangeImageCreate(input, angularResolution, maxAngleWidth, maxAngleHeight)
                : rangeImageCreateFromPose(input, sensorPose, angularResolution, maxAngleWidth, maxAngleHeight);
            GC.KeepAlive(cloud);
            return new RangeImage(handle);
        }

        private static void ValidateSensorPose(float[] sensorPose)
        {
            if (sensorPose == null) throw new ArgumentNullException(nameof(sensorPose));
            if (sensorPose.Length != 16 ||
                Array.Exists(sensorPose, value => float.IsNaN(value) || float.IsInfinity(value)) ||
                sensorPose[12] != 0 || sensorPose[13] != 0 || sensorPose[14] != 0 || sensorPose[15] != 1)
                throw new ArgumentException("Expected a finite, row-major 4x4 sensor-to-cloud pose.", nameof(sensorPose));

            // RangeImage inverts this affine matrix as an isometry.
            const double tolerance = 1e-4;
            const string rotationError = "The sensor pose must contain a proper rotation.";
            for (int row = 0; row < 12; row += 4)
                for (int other = row; other < 12; other += 4)
                {
                    double dot = (double)sensorPose[row] * sensorPose[other] +
                        (double)sensorPose[row + 1] * sensorPose[other + 1] +
                        (double)sensorPose[row + 2] * sensorPose[other + 2];
                    if (Math.Abs(dot - (row == other ? 1 : 0)) > tolerance)
                        throw new ArgumentException(rotationError, nameof(sensorPose));
                }

            double determinant =
                sensorPose[0] * ((double)sensorPose[5] * sensorPose[10] - (double)sensorPose[6] * sensorPose[9]) -
                sensorPose[1] * ((double)sensorPose[4] * sensorPose[10] - (double)sensorPose[6] * sensorPose[8]) +
                sensorPose[2] * ((double)sensorPose[4] * sensorPose[9] - (double)sensorPose[5] * sensorPose[8]);
            if (Math.Abs(determinant - 1) > tolerance)
                throw new ArgumentException(rotationError, nameof(sensorPose));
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

        internal NativeSafeHandle Handle
        {
            get
            {
                ThrowIfDisposed();
                return _handle;
            }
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

    /// <summary>Bit indices used by BorderDescription.Traits.</summary>
    public enum BorderTrait
    {
        ObstacleBorder = 0,
        ShadowBorder = 1,
        VeilPoint = 2,
        ShadowBorderTop = 3,
        ShadowBorderRight = 4,
        ShadowBorderBottom = 5,
        ShadowBorderLeft = 6,
        ObstacleBorderTop = 7,
        ObstacleBorderRight = 8,
        ObstacleBorderBottom = 9,
        ObstacleBorderLeft = 10,
        VeilPointTop = 11,
        VeilPointRight = 12,
        VeilPointBottom = 13,
        VeilPointLeft = 14
    }

    /// <summary>A range-image border pixel and its PCL BorderTraits bitmask.</summary>
    public readonly struct BorderDescription
    {
        internal BorderDescription(int x, int y, uint traits)
        {
            X = x;
            Y = y;
            Traits = traits;
        }

        public int X { get; }
        public int Y { get; }
        public uint Traits { get; }

        public bool HasTrait(BorderTrait trait)
        {
            return (Traits & (1u << (int)trait)) != 0;
        }

        public bool IsObstacleBorder { get { return HasTrait(BorderTrait.ObstacleBorder); } }
        public bool IsShadowBorder { get { return HasTrait(BorderTrait.ShadowBorder); } }
        public bool IsVeilPoint { get { return HasTrait(BorderTrait.VeilPoint); } }
    }

    /// <summary>PCL RangeImageBorderExtractor.</summary>
    public static class RangeImageBorderExtractor
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int rangeImageBorderDescriptionsEx(
            NativeSafeHandle rangeImage, [Out] int[] values, int capacity);

        public static BorderDescription[] Compute(RangeImage range)
        {
            if (range == null) throw new ArgumentNullException(nameof(range));
            var pixels = checked(range.Width * range.Height);
            if (pixels == 0)
                return Array.Empty<BorderDescription>();

            var values = new int[checked(pixels * 3)];
            var count = rangeImageBorderDescriptionsEx(range.Handle, values, values.Length);
            if (count < 0)
                throw new InvalidOperationException("Border extraction failed.");

            var borders = new BorderDescription[count];
            for (var i = 0; i < count; ++i)
                borders[i] = new BorderDescription(
                    values[i * 3], values[i * 3 + 1], unchecked((uint)values[i * 3 + 2]));
            return borders;
        }
    }

    /// <summary>PCL NarfKeypoint.</summary>
    public static class NarfKeypoint
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int narfKeypointIndices(
            NativeSafeHandle rangeImage, double supportSize, double minInterest, int maxPoints,
            [Out] int[] indices, int capacity);

        public static int[] Compute(
            RangeImage range, double supportSize, double minInterest = 0.45, int maxPoints = 0)
        {
            if (range == null) throw new ArgumentNullException(nameof(range));
            if (!(supportSize > 0) || double.IsInfinity(supportSize))
                throw new ArgumentOutOfRangeException(nameof(supportSize));
            if (!(minInterest >= 0) || double.IsInfinity(minInterest))
                throw new ArgumentOutOfRangeException(nameof(minInterest));
            if (maxPoints < 0)
                throw new ArgumentOutOfRangeException(nameof(maxPoints));

            var pixels = checked(range.Width * range.Height);
            if (pixels == 0)
                return Array.Empty<int>();

            var indices = new int[pixels];
            var count = narfKeypointIndices(
                range.Handle, supportSize, minInterest, maxPoints, indices, indices.Length);
            if (count < 0)
                throw new InvalidOperationException("NARF keypoint extraction failed.");
            if (count != indices.Length)
                Array.Resize(ref indices, count);
            return indices;
        }
    }

    /// <summary>PCL NarfDescriptor producing Narf36 features.</summary>
    public static class NarfDescriptor
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int narfDescriptors(
            NativeSafeHandle rangeImage, [In] int[] indices, int count, double supportSize,
            int rotationInvariant, [Out] float[] output, int capacity);

        public static Narf36[] Compute(
            RangeImage range, int[] indices, double supportSize, bool rotationInvariant = true)
        {
            if (range == null) throw new ArgumentNullException(nameof(range));
            if (indices == null) throw new ArgumentNullException(nameof(indices));
            if (!(supportSize > 0) || double.IsInfinity(supportSize))
                throw new ArgumentOutOfRangeException(nameof(supportSize));
            if (indices.Length == 0)
                return Array.Empty<Narf36>();

            var pixelCount = checked(range.Width * range.Height);
            foreach (var index in indices)
            {
                if (index < 0 || index >= pixelCount)
                    throw new ArgumentOutOfRangeException(nameof(indices));
            }

            const int floatsPerDescriptor = 6 + Narf36.DescriptorSize;
            var values = new float[checked(indices.Length * floatsPerDescriptor)];
            var count = narfDescriptors(
                range.Handle, indices, indices.Length, supportSize, rotationInvariant ? 1 : 0,
                values, values.Length);
            // Multiple dominant rotations can produce more than one descriptor per keypoint.
            // An undersized buffer returns the negated number of floats required.
            if (count < -values.Length)
            {
                values = new float[checked(-count)];
                count = narfDescriptors(
                    range.Handle, indices, indices.Length, supportSize, rotationInvariant ? 1 : 0,
                    values, values.Length);
            }
            if (count < 0)
                throw new InvalidOperationException("NARF descriptor computation failed.");

            var descriptors = new Narf36[count];
            for (var i = 0; i < count; ++i)
            {
                var offset = i * floatsPerDescriptor;
                var bins = new float[Narf36.DescriptorSize];
                Array.Copy(values, offset + 6, bins, 0, bins.Length);
                descriptors[i] = new Narf36(
                    values[offset], values[offset + 1], values[offset + 2],
                    values[offset + 3], values[offset + 4], values[offset + 5], bins);
            }
            return descriptors;
        }
    }

    /// <summary>PCL RangeImageVisualizer; opens a native VTK window and blocks until it is closed.</summary>
    public static class RangeImageVisualizer
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int rangeImageVisualizerShow(
            NativeSafeHandle rangeImage, double minValue, double maxValue, int grayscale,
            [MarshalAs(UnmanagedType.LPStr)] string title);

        public static void Show(
            RangeImage range, float minValue = float.NegativeInfinity,
            float maxValue = float.PositiveInfinity, bool grayscale = false,
            string title = "Range Image")
        {
            if (range == null) throw new ArgumentNullException(nameof(range));
            if (rangeImageVisualizerShow(
                range.Handle, minValue, maxValue, grayscale ? 1 : 0, title) != 0)
                throw new InvalidOperationException("Range image visualization failed.");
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
