using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    public readonly struct PointNormal
    {
        public PointNormal(float x, float y, float z, float curvature)
        {
            X = x;
            Y = y;
            Z = z;
            Curvature = curvature;
        }

        public float X { get; }
        public float Y { get; }
        public float Z { get; }
        public float Curvature { get; }
    }

    public static class Features
    {
        public const int FpfhBinCount = 33;

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudEstimateNormals(IntPtr input, double radius, [Out] float[] output, int count);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudEstimateFpfh(IntPtr input, double normalRadius, double featureRadius,
            [Out] float[] output, int count);

        /// <summary>Estimates a normal and curvature for each point, in input order.</summary>
        /// <remarks>PCL returns NaN components where a neighborhood cannot define a normal.</remarks>
        public static PointNormal[] EstimateNormals(PointCloudXYZ cloud, double radius)
        {
            CloudAlgorithmInterop.Positive(radius, nameof(radius));
            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            var count = cloud.Size;
            var values = new float[checked(count * 4)];
            var status = cloudEstimateNormals(input, radius, values, count);
            GC.KeepAlive(cloud);
            CloudAlgorithmInterop.CheckStatus(status, nameof(EstimateNormals));

            var normals = new PointNormal[count];
            for (int point = 0; point < count; ++point)
            {
                int offset = point * 4;
                normals[point] = new PointNormal(values[offset], values[offset + 1], values[offset + 2], values[offset + 3]);
            }
            return normals;
        }

        /// <summary>Estimates normals and returns them as a normal cloud.</summary>
        public static PointCloudNormal EstimateNormalCloud(PointCloudXYZ cloud, double radius)
        {
            return EstimateNormals(cloud, radius).ToPointCloudNormal();
        }

        /// <summary>Estimates normals and returns them combined with the source positions.</summary>
        public static PointCloudPointNormal EstimatePointNormalCloud(PointCloudXYZ cloud, double radius)
        {
            using (var normals = EstimateNormalCloud(cloud, radius))
            {
                return PointCloudPointNormal.FromXyzAndNormals(cloud, normals);
            }
        }

        /// <summary>Computes 33 FPFH bins per point, packed consecutively in input order.</summary>
        /// <remarks>Use a normal radius that produces finite normals at every point.</remarks>
        public static float[] ComputeFpfh(PointCloudXYZ cloud, double normalRadius, double featureRadius)
        {
            CloudAlgorithmInterop.Positive(normalRadius, nameof(normalRadius));
            CloudAlgorithmInterop.Positive(featureRadius, nameof(featureRadius));
            if (featureRadius <= normalRadius)
                throw new ArgumentOutOfRangeException(nameof(featureRadius), "The FPFH radius must exceed the normal radius.");

            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            var count = cloud.Size;
            var descriptors = new float[checked(count * FpfhBinCount)];
            var status = cloudEstimateFpfh(input, normalRadius, featureRadius, descriptors, count);
            GC.KeepAlive(cloud);
            CloudAlgorithmInterop.CheckStatus(status, nameof(ComputeFpfh));
            return descriptors;
        }
    }
}
