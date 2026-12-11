using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>Field-preserving filter overloads for typed point clouds.</summary>
    public partial class Filter
    {
        private const int KindXyzI = 1;
        private const int KindXyzRgb = 2;
        private const int KindXyzRgba = 3;
        private const int KindPointNormal = 4;

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int typedFilterVoxel(IntPtr input, IntPtr output, int kind, double leafSize);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int typedFilterStatistical(
            IntPtr input, IntPtr output, int kind, int meanK, float stddevMultiplier, int negative);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int typedFilterRadius(
            IntPtr input, IntPtr output, int kind, double radius, int minNeighbors, int negative);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int typedFilterPassThrough(
            IntPtr input, IntPtr output, int kind,
            [MarshalAs(UnmanagedType.LPStr)] string fieldName, double limitMin, double limitMax);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int typedFilterBilateral(
            IntPtr input, IntPtr output, int kind, double sigmaS, double sigmaR);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int typedFilterCropBox(
            IntPtr input, IntPtr output, int kind,
            double minX, double minY, double minZ, double maxX, double maxY, double maxZ, int negative);

        // ---------------------------------------------------------------- XYZI

        public static void VoxelDownSample(PointCloudXYZI input, PointCloudXYZI output, double leafSize)
        {
            EnsureClouds(input, output);
            ValidateLeaf(leafSize);
            var status = typedFilterVoxel(input.PointCloudXYZIPointer, output.PointCloudXYZIPointer, KindXyzI, leafSize);
            Complete(status, input, output, nameof(VoxelDownSample));
        }

        public static void StatisticalOutlierRemoval(
            PointCloudXYZI input, PointCloudXYZI output, int meanK, float stddevMultiplier, bool negative = false)
        {
            EnsureClouds(input, output);
            ValidateStatistical(meanK, stddevMultiplier);
            var status = typedFilterStatistical(
                input.PointCloudXYZIPointer, output.PointCloudXYZIPointer,
                KindXyzI, meanK, stddevMultiplier, negative ? 1 : 0);
            Complete(status, input, output, nameof(StatisticalOutlierRemoval));
        }

        public static void RadiusOutlierRemoval(
            PointCloudXYZI input, PointCloudXYZI output, double radius, int minNeighbors, bool negative = false)
        {
            EnsureClouds(input, output);
            ValidateRadius(radius, minNeighbors);
            var status = typedFilterRadius(
                input.PointCloudXYZIPointer, output.PointCloudXYZIPointer,
                KindXyzI, radius, minNeighbors, negative ? 1 : 0);
            Complete(status, input, output, nameof(RadiusOutlierRemoval));
        }

        public static void PassThrough(
            PointCloudXYZI input, PointCloudXYZI output, string fieldName, double limitMin, double limitMax)
        {
            EnsureClouds(input, output);
            ValidatePassThrough(fieldName, limitMin, limitMax);
            var status = typedFilterPassThrough(
                input.PointCloudXYZIPointer, output.PointCloudXYZIPointer,
                KindXyzI, fieldName, limitMin, limitMax);
            Complete(status, input, output, nameof(PassThrough));
        }

        public static void CropBox(
            PointCloudXYZI input, PointCloudXYZI output,
            float minX, float minY, float minZ, float maxX, float maxY, float maxZ, bool negative = false)
        {
            EnsureClouds(input, output);
            ValidateCropBox(minX, minY, minZ, maxX, maxY, maxZ);
            var status = typedFilterCropBox(
                input.PointCloudXYZIPointer, output.PointCloudXYZIPointer,
                KindXyzI, minX, minY, minZ, maxX, maxY, maxZ, negative ? 1 : 0);
            Complete(status, input, output, nameof(CropBox));
        }

        /// <summary>Bilateral filter for XYZI clouds; sigmaS is the half window size and sigmaR the intensity deviation.</summary>
        public static void BilateralFilter(
            PointCloudXYZI input, PointCloudXYZI output, double sigmaS, double sigmaR)
        {
            EnsureClouds(input, output);
            ValidateBilateral(sigmaS, sigmaR);
            var status = typedFilterBilateral(
                input.PointCloudXYZIPointer, output.PointCloudXYZIPointer, KindXyzI, sigmaS, sigmaR);
            Complete(status, input, output, nameof(BilateralFilter));
        }

        // ---------------------------------------------------------------- XYZRGB

        public static void VoxelDownSample(PointCloudXYZRGB input, PointCloudXYZRGB output, double leafSize)
        {
            EnsureClouds(input, output);
            ValidateLeaf(leafSize);
            var status = typedFilterVoxel(
                input.PointCloudXYZRGBPointer, output.PointCloudXYZRGBPointer, KindXyzRgb, leafSize);
            Complete(status, input, output, nameof(VoxelDownSample));
        }

        public static void StatisticalOutlierRemoval(
            PointCloudXYZRGB input, PointCloudXYZRGB output, int meanK, float stddevMultiplier, bool negative = false)
        {
            EnsureClouds(input, output);
            ValidateStatistical(meanK, stddevMultiplier);
            var status = typedFilterStatistical(
                input.PointCloudXYZRGBPointer, output.PointCloudXYZRGBPointer,
                KindXyzRgb, meanK, stddevMultiplier, negative ? 1 : 0);
            Complete(status, input, output, nameof(StatisticalOutlierRemoval));
        }

        public static void RadiusOutlierRemoval(
            PointCloudXYZRGB input, PointCloudXYZRGB output, double radius, int minNeighbors, bool negative = false)
        {
            EnsureClouds(input, output);
            ValidateRadius(radius, minNeighbors);
            var status = typedFilterRadius(
                input.PointCloudXYZRGBPointer, output.PointCloudXYZRGBPointer,
                KindXyzRgb, radius, minNeighbors, negative ? 1 : 0);
            Complete(status, input, output, nameof(RadiusOutlierRemoval));
        }

        public static void PassThrough(
            PointCloudXYZRGB input, PointCloudXYZRGB output, string fieldName, double limitMin, double limitMax)
        {
            EnsureClouds(input, output);
            ValidatePassThrough(fieldName, limitMin, limitMax);
            var status = typedFilterPassThrough(
                input.PointCloudXYZRGBPointer, output.PointCloudXYZRGBPointer,
                KindXyzRgb, fieldName, limitMin, limitMax);
            Complete(status, input, output, nameof(PassThrough));
        }

        public static void CropBox(
            PointCloudXYZRGB input, PointCloudXYZRGB output,
            float minX, float minY, float minZ, float maxX, float maxY, float maxZ, bool negative = false)
        {
            EnsureClouds(input, output);
            ValidateCropBox(minX, minY, minZ, maxX, maxY, maxZ);
            var status = typedFilterCropBox(
                input.PointCloudXYZRGBPointer, output.PointCloudXYZRGBPointer,
                KindXyzRgb, minX, minY, minZ, maxX, maxY, maxZ, negative ? 1 : 0);
            Complete(status, input, output, nameof(CropBox));
        }

        // ---------------------------------------------------------------- XYZRGBA

        public static void VoxelDownSample(PointCloudXYZRGBA input, PointCloudXYZRGBA output, double leafSize)
        {
            EnsureClouds(input, output);
            ValidateLeaf(leafSize);
            var status = typedFilterVoxel(
                input.PointCloudXYZRGBAPointer, output.PointCloudXYZRGBAPointer, KindXyzRgba, leafSize);
            Complete(status, input, output, nameof(VoxelDownSample));
        }

        public static void StatisticalOutlierRemoval(
            PointCloudXYZRGBA input, PointCloudXYZRGBA output, int meanK, float stddevMultiplier, bool negative = false)
        {
            EnsureClouds(input, output);
            ValidateStatistical(meanK, stddevMultiplier);
            var status = typedFilterStatistical(
                input.PointCloudXYZRGBAPointer, output.PointCloudXYZRGBAPointer,
                KindXyzRgba, meanK, stddevMultiplier, negative ? 1 : 0);
            Complete(status, input, output, nameof(StatisticalOutlierRemoval));
        }

        public static void RadiusOutlierRemoval(
            PointCloudXYZRGBA input, PointCloudXYZRGBA output, double radius, int minNeighbors, bool negative = false)
        {
            EnsureClouds(input, output);
            ValidateRadius(radius, minNeighbors);
            var status = typedFilterRadius(
                input.PointCloudXYZRGBAPointer, output.PointCloudXYZRGBAPointer,
                KindXyzRgba, radius, minNeighbors, negative ? 1 : 0);
            Complete(status, input, output, nameof(RadiusOutlierRemoval));
        }

        public static void PassThrough(
            PointCloudXYZRGBA input, PointCloudXYZRGBA output, string fieldName, double limitMin, double limitMax)
        {
            EnsureClouds(input, output);
            ValidatePassThrough(fieldName, limitMin, limitMax);
            var status = typedFilterPassThrough(
                input.PointCloudXYZRGBAPointer, output.PointCloudXYZRGBAPointer,
                KindXyzRgba, fieldName, limitMin, limitMax);
            Complete(status, input, output, nameof(PassThrough));
        }

        public static void CropBox(
            PointCloudXYZRGBA input, PointCloudXYZRGBA output,
            float minX, float minY, float minZ, float maxX, float maxY, float maxZ, bool negative = false)
        {
            EnsureClouds(input, output);
            ValidateCropBox(minX, minY, minZ, maxX, maxY, maxZ);
            var status = typedFilterCropBox(
                input.PointCloudXYZRGBAPointer, output.PointCloudXYZRGBAPointer,
                KindXyzRgba, minX, minY, minZ, maxX, maxY, maxZ, negative ? 1 : 0);
            Complete(status, input, output, nameof(CropBox));
        }

        // ---------------------------------------------------------------- PointNormal

        public static void VoxelDownSample(
            PointCloudPointNormal input, PointCloudPointNormal output, double leafSize)
        {
            EnsureClouds(input, output);
            ValidateLeaf(leafSize);
            var status = typedFilterVoxel(
                input.PointCloudPointNormalPointer, output.PointCloudPointNormalPointer,
                KindPointNormal, leafSize);
            Complete(status, input, output, nameof(VoxelDownSample));
        }

        public static void StatisticalOutlierRemoval(
            PointCloudPointNormal input, PointCloudPointNormal output,
            int meanK, float stddevMultiplier, bool negative = false)
        {
            EnsureClouds(input, output);
            ValidateStatistical(meanK, stddevMultiplier);
            var status = typedFilterStatistical(
                input.PointCloudPointNormalPointer, output.PointCloudPointNormalPointer,
                KindPointNormal, meanK, stddevMultiplier, negative ? 1 : 0);
            Complete(status, input, output, nameof(StatisticalOutlierRemoval));
        }

        public static void RadiusOutlierRemoval(
            PointCloudPointNormal input, PointCloudPointNormal output,
            double radius, int minNeighbors, bool negative = false)
        {
            EnsureClouds(input, output);
            ValidateRadius(radius, minNeighbors);
            var status = typedFilterRadius(
                input.PointCloudPointNormalPointer, output.PointCloudPointNormalPointer,
                KindPointNormal, radius, minNeighbors, negative ? 1 : 0);
            Complete(status, input, output, nameof(RadiusOutlierRemoval));
        }

        public static void PassThrough(
            PointCloudPointNormal input, PointCloudPointNormal output,
            string fieldName, double limitMin, double limitMax)
        {
            EnsureClouds(input, output);
            ValidatePassThrough(fieldName, limitMin, limitMax);
            var status = typedFilterPassThrough(
                input.PointCloudPointNormalPointer, output.PointCloudPointNormalPointer,
                KindPointNormal, fieldName, limitMin, limitMax);
            Complete(status, input, output, nameof(PassThrough));
        }

        public static void CropBox(
            PointCloudPointNormal input, PointCloudPointNormal output,
            float minX, float minY, float minZ, float maxX, float maxY, float maxZ, bool negative = false)
        {
            EnsureClouds(input, output);
            ValidateCropBox(minX, minY, minZ, maxX, maxY, maxZ);
            var status = typedFilterCropBox(
                input.PointCloudPointNormalPointer, output.PointCloudPointNormalPointer,
                KindPointNormal, minX, minY, minZ, maxX, maxY, maxZ, negative ? 1 : 0);
            Complete(status, input, output, nameof(CropBox));
        }

        // ---------------------------------------------------------------- helpers

        private static void EnsureClouds(object input, object output)
        {
            if (input == null) throw new ArgumentNullException("input");
            if (output == null) throw new ArgumentNullException("output");
        }

        private static void Complete(int status, object input, object output, string operation)
        {
            GC.KeepAlive(input);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, operation);
        }

        private static void ValidateLeaf(double leafSize)
        {
            if (!(leafSize > 0) || double.IsInfinity(leafSize))
                throw new ArgumentOutOfRangeException(nameof(leafSize), "The leaf size must be finite and positive.");
        }

        private static void ValidateStatistical(int meanK, float stddevMultiplier)
        {
            if (meanK <= 0)
                throw new ArgumentOutOfRangeException(nameof(meanK));
            if (!(stddevMultiplier > 0) || float.IsInfinity(stddevMultiplier))
                throw new ArgumentOutOfRangeException(nameof(stddevMultiplier));
        }

        private static void ValidateBilateral(double sigmaS, double sigmaR)
        {
            if (!(sigmaS > 0) || double.IsInfinity(sigmaS))
                throw new ArgumentOutOfRangeException(nameof(sigmaS));
            if (!(sigmaR > 0) || double.IsInfinity(sigmaR))
                throw new ArgumentOutOfRangeException(nameof(sigmaR));
        }

        private static void ValidateRadius(double radius, int minNeighbors)
        {
            if (!(radius > 0) || double.IsInfinity(radius))
                throw new ArgumentOutOfRangeException(nameof(radius));
            if (minNeighbors < 1)
                throw new ArgumentOutOfRangeException(nameof(minNeighbors));
        }

        private static void ValidatePassThrough(string fieldName, double limitMin, double limitMax)
        {
            if (string.IsNullOrEmpty(fieldName))
                throw new ArgumentException("The field name must not be empty.", nameof(fieldName));
            if (!(limitMin <= limitMax) || double.IsNaN(limitMin) || double.IsNaN(limitMax) ||
                double.IsInfinity(limitMin) || double.IsInfinity(limitMax))
                throw new ArgumentException("Pass-through limits must be finite, with minimum <= maximum.");
        }

        private static void ValidateCropBox(
            float minX, float minY, float minZ, float maxX, float maxY, float maxZ)
        {
            if (!(minX <= maxX && minY <= maxY && minZ <= maxZ) ||
                float.IsInfinity(minX) || float.IsInfinity(minY) || float.IsInfinity(minZ) ||
                float.IsInfinity(maxX) || float.IsInfinity(maxY) || float.IsInfinity(maxZ))
                throw new ArgumentException("Box bounds must be finite, with minima less than or equal to maxima.");
        }
    }
}
