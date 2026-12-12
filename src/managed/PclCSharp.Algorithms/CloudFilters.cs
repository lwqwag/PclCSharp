using System;
using System.Linq;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    public partial class Filter
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudRemoveNonFinite(IntPtr input, IntPtr output);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudCropBox(IntPtr input, IntPtr output,
            float minX, float minY, float minZ, float maxX, float maxY, float maxZ, int negative);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudRandomSample(IntPtr input, IntPtr output, uint count, uint seed);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudExtractIndices(IntPtr input, IntPtr output, [In] int[] indices, int count, int negative);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudExtractNormalIndices(IntPtr input, IntPtr output, [In] int[] indices, int count, int negative);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudProjectOnPlane(IntPtr input, IntPtr output, float a, float b, float c, float d);

        /// <summary>Copies the points whose XYZ coordinates are all finite.</summary>
        public static void RemoveNonFinite(PointCloudXYZ input, PointCloudXYZ output)
        {
            CloudAlgorithmInterop.Apply(input, output, cloudRemoveNonFinite, nameof(RemoveNonFinite));
        }

        /// <summary>Keeps the points inside an axis-aligned box, or outside it when <paramref name="negative"/> is true.</summary>
        public static void CropBox(PointCloudXYZ input, PointCloudXYZ output, float minX, float minY, float minZ,
            float maxX, float maxY, float maxZ, bool negative = false)
        {
            if (!(minX <= maxX && minY <= maxY && minZ <= maxZ) ||
                float.IsInfinity(minX) || float.IsInfinity(minY) || float.IsInfinity(minZ) ||
                float.IsInfinity(maxX) || float.IsInfinity(maxY) || float.IsInfinity(maxZ))
                throw new ArgumentException("Box bounds must be finite, with minima less than or equal to maxima.");

            CloudAlgorithmInterop.Apply(input, output,
                (source, result) => cloudCropBox(source, result, minX, minY, minZ, maxX, maxY, maxZ, negative ? 1 : 0),
                nameof(CropBox));
        }

        /// <summary>Selects up to <paramref name="count"/> points without replacement.</summary>
        public static void RandomSample(PointCloudXYZ input, PointCloudXYZ output, int count, uint seed = 0)
        {
            if (count < 0)
                throw new ArgumentOutOfRangeException(nameof(count));
            CloudAlgorithmInterop.Apply(input, output,
                (source, result) => cloudRandomSample(source, result, (uint)count, seed), nameof(RandomSample));
        }

        /// <summary>Returns the points at the given zero-based indices, or their complement.</summary>
        public static void ExtractIndices(PointCloudXYZ input, PointCloudXYZ output, int[] indices, bool negative = false)
        {
            if (indices == null)
                throw new ArgumentNullException(nameof(indices));
            var selected = indices.Distinct().ToArray();
            CloudAlgorithmInterop.Apply(input, output,
                (source, result) => cloudExtractIndices(source, result, selected, selected.Length, negative ? 1 : 0),
                nameof(ExtractIndices));
        }

        /// <summary>Extracts normals in the same order as the XYZ overload, or their complement in input order.</summary>
        public static void ExtractIndices(PointCloudNormal input, PointCloudNormal output, int[] indices, bool negative = false)
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            if (output == null) throw new ArgumentNullException(nameof(output));
            if (indices == null) throw new ArgumentNullException(nameof(indices));
            var selected = indices.Distinct().ToArray();
            int status = cloudExtractNormalIndices(input.PointCloudNormalPointer, output.PointCloudNormalPointer,
                selected, selected.Length, negative ? 1 : 0);
            GC.KeepAlive(input);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, nameof(ExtractIndices));
        }

        /// <summary>Projects all points onto the plane ax + by + cz + d = 0.</summary>
        public static void ProjectOnPlane(PointCloudXYZ input, PointCloudXYZ output, float a, float b, float c, float d)
        {
            CloudAlgorithmInterop.Apply(input, output,
                (source, result) => cloudProjectOnPlane(source, result, a, b, c, d), nameof(ProjectOnPlane));
        }
    }
}
