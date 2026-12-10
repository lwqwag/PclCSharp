using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    public sealed class RegistrationResult
    {
        internal RegistrationResult(bool converged, float[] transformation, double fitnessScore)
        {
            Converged = converged;
            Transformation = transformation;
            FitnessScore = fitnessScore;
        }

        public bool Converged { get; }

        /// <summary>The 4 × 4 source-to-target matrix, stored in row-major order.</summary>
        public float[] Transformation { get; }

        /// <summary>PCL's mean squared nearest-neighbor fitness score. Lower values indicate a closer fit.</summary>
        public double FitnessScore { get; }
    }

    public static class Registration
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudAlignIcp(IntPtr source, IntPtr target, IntPtr output, int maxIterations,
            double maxCorrespondenceDistance, double transformationEpsilon, [In] float[] initialTransform,
            [Out] float[] transform, out double fitness);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudAlignGicp(IntPtr source, IntPtr target, IntPtr output, int maxIterations,
            double maxCorrespondenceDistance, double transformationEpsilon, int correspondenceNeighbors,
            [In] float[] initialTransform, [Out] float[] transform, out double fitness);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudAlignNdt(IntPtr source, IntPtr target, IntPtr output, int maxIterations,
            float resolution, double stepSize, double transformationEpsilon, [In] float[] initialTransform,
            [Out] float[] transform, out double fitness);

        private delegate int AlignClouds(IntPtr source, IntPtr target, IntPtr output,
            float[] transform, out double fitness);

        /// <summary>Aligns XYZ clouds using point-to-point Iterative Closest Point (ICP).</summary>
        public static RegistrationResult IterativeClosestPoint(PointCloudXYZ source, PointCloudXYZ target,
            PointCloudXYZ output, double maxCorrespondenceDistance, int maxIterations = 50,
            double transformationEpsilon = 1e-6, float[] initialTransform = null)
        {
            CloudAlgorithmInterop.Positive(maxCorrespondenceDistance, nameof(maxCorrespondenceDistance));
            ValidateOptions(maxIterations, transformationEpsilon, initialTransform);
            return Align(source, target, output, (IntPtr from, IntPtr to, IntPtr aligned, float[] matrix, out double score) =>
                cloudAlignIcp(from, to, aligned, maxIterations, maxCorrespondenceDistance, transformationEpsilon,
                    initialTransform, matrix, out score), nameof(IterativeClosestPoint));
        }

        /// <summary>Aligns XYZ clouds using Generalized ICP and local covariance estimates.</summary>
        public static RegistrationResult GeneralizedIterativeClosestPoint(PointCloudXYZ source, PointCloudXYZ target,
            PointCloudXYZ output, double maxCorrespondenceDistance, int correspondenceNeighbors = 20,
            int maxIterations = 50, double transformationEpsilon = 1e-6, float[] initialTransform = null)
        {
            CloudAlgorithmInterop.Positive(maxCorrespondenceDistance, nameof(maxCorrespondenceDistance));
            if (correspondenceNeighbors < 3)
                throw new ArgumentOutOfRangeException(nameof(correspondenceNeighbors));
            ValidateOptions(maxIterations, transformationEpsilon, initialTransform);
            return Align(source, target, output, (IntPtr from, IntPtr to, IntPtr aligned, float[] matrix, out double score) =>
                cloudAlignGicp(from, to, aligned, maxIterations, maxCorrespondenceDistance, transformationEpsilon,
                    correspondenceNeighbors, initialTransform, matrix, out score), nameof(GeneralizedIterativeClosestPoint));
        }

        /// <summary>Aligns XYZ clouds using the Normal Distributions Transform (NDT).</summary>
        public static RegistrationResult NormalDistributionsTransform(PointCloudXYZ source, PointCloudXYZ target,
            PointCloudXYZ output, float resolution, double stepSize = 0.1, int maxIterations = 50,
            double transformationEpsilon = 0.01, float[] initialTransform = null)
        {
            CloudAlgorithmInterop.Positive(resolution, nameof(resolution));
            CloudAlgorithmInterop.Positive(stepSize, nameof(stepSize));
            ValidateOptions(maxIterations, transformationEpsilon, initialTransform);
            return Align(source, target, output, (IntPtr from, IntPtr to, IntPtr aligned, float[] matrix, out double score) =>
                cloudAlignNdt(from, to, aligned, maxIterations, resolution, stepSize, transformationEpsilon,
                    initialTransform, matrix, out score), nameof(NormalDistributionsTransform));
        }

        private static void ValidateOptions(int maxIterations, double transformationEpsilon, float[] initialTransform)
        {
            if (maxIterations <= 0)
                throw new ArgumentOutOfRangeException(nameof(maxIterations));
            CloudAlgorithmInterop.Positive(transformationEpsilon, nameof(transformationEpsilon));
            if (initialTransform != null && (initialTransform.Length != 16 ||
                Array.Exists(initialTransform, value => float.IsNaN(value) || float.IsInfinity(value)) ||
                initialTransform[12] != 0 || initialTransform[13] != 0 || initialTransform[14] != 0 || initialTransform[15] != 1))
                throw new ArgumentException("The initial transform must be a finite, row-major affine 4 × 4 matrix.",
                    nameof(initialTransform));
        }

        private static RegistrationResult Align(PointCloudXYZ source, PointCloudXYZ target, PointCloudXYZ output,
            AlignClouds align, string name)
        {
            var transform = new float[16];
            var status = align(CloudAlgorithmInterop.GetPointer(source, nameof(source)),
                CloudAlgorithmInterop.GetPointer(target, nameof(target)), CloudAlgorithmInterop.GetPointer(output, nameof(output)),
                transform, out double fitness);
            GC.KeepAlive(source);
            GC.KeepAlive(target);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, name);
            return new RegistrationResult(status == 1, transform, fitness);
        }
    }
}
