using System;
using System.Runtime.InteropServices;

namespace PclCSharp
{
    public partial class Filter
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pcdFieldsExtractIndices(NativeSafeHandle handle, [In] int[] indices,
            int count, int negative, out IntPtr output);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pcdFieldsVoxelDownSample(NativeSafeHandle handle, double leafSize,
            [In] int[] preserveFields, int preserveCount, out IntPtr output);

        /// <summary>Copies whole PCD records into a new, independently disposable cloud.</summary>
        /// <remarks>Each index is used once in first-occurrence order. The complement retains input order.</remarks>
        public static PcdFields ExtractIndices(PcdFields input, int[] indices, bool negative = false)
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            if (indices == null) throw new ArgumentNullException(nameof(indices));
            var handle = input.Handle;
            foreach (int row in indices)
                if (row < 0 || row >= input.PointCount) throw new ArgumentOutOfRangeException(nameof(indices));
            IntPtr result;
            int status = pcdFieldsExtractIndices(handle, indices, indices.Length, negative ? 1 : 0, out result);
            CloudAlgorithmInterop.CheckStatus(status, nameof(ExtractIndices));
            return PcdFields.FromNative(result);
        }

        /// <summary>Returns a new PCD cloud with one centroid per occupied voxel, skipping nonfinite XYZ rows.</summary>
        /// <param name="input">Cloud with scalar Float32 or Float64 x, y and z fields.</param>
        /// <param name="leafSize">Positive voxel side length in the input coordinate units.</param>
        /// <param name="preserveFields">Extra fields to copy from the first input row per voxel.
        /// Integer fields, sid, label, rgb and rgba are always copied. Other floating components
        /// are averaged over finite values, falling back to the first row if none are finite.</param>
        public static PcdFields VoxelDownSample(PcdFields input, double leafSize, params string[] preserveFields)
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            if (preserveFields == null) throw new ArgumentNullException(nameof(preserveFields));
            var handle = input.Handle;
            CloudAlgorithmInterop.Positive(leafSize, nameof(leafSize));
            var fields = new int[preserveFields.Length];
            for (int i = 0; i < fields.Length; ++i)
            {
                string name = preserveFields[i];
                if (name == "x" || name == "y" || name == "z")
                    throw new ArgumentException("Coordinate fields must be averaged.", nameof(preserveFields));
                fields[i] = Array.IndexOf(input.Fields, input.FindField(name));
            }
            IntPtr result;
            int status = pcdFieldsVoxelDownSample(handle, leafSize, fields, fields.Length, out result);
            if (status == -1)
                throw new ArgumentException("Expected scalar Float32 or Float64 x, y, z within the voxel grid range.", nameof(input));
            CloudAlgorithmInterop.CheckStatus(status, nameof(VoxelDownSample));
            return PcdFields.FromNative(result);
        }
    }
}
