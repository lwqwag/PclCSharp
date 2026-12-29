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
        private static extern int cloudAlignIcpNonLinear(IntPtr source, IntPtr target, IntPtr output, int maxIterations,
            double maxCorrespondenceDistance, double transformationEpsilon, float curvatureWeight,
            [In] float[] initialTransform, [Out] float[] transform, out double fitness);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudAlignGicp(IntPtr source, IntPtr target, IntPtr output, int maxIterations,
            double maxCorrespondenceDistance, double transformationEpsilon, int correspondenceNeighbors,
            [In] float[] initialTransform, [Out] float[] transform, out double fitness);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudAlignNdt(IntPtr source, IntPtr target, IntPtr output, int maxIterations,
            float resolution, double stepSize, double transformationEpsilon, [In] float[] initialTransform,
            [Out] float[] transform, out double fitness);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudAlignPrerejective(IntPtr source, IntPtr target, IntPtr output,
            double normalRadius, double featureRadius, double maxCorrespondenceDistance, int maxIterations,
            int numberOfSamples, int correspondenceRandomness, float similarityThreshold, float inlierFraction,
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

        /// <summary>Aligns point-and-normal clouds using nonlinear ICP and optionally curvature-aware matching.</summary>
        /// <remarks>
        /// Correspondence distance is measured in XYZ and weighted curvature. A zero curvature weight uses XYZ only.
        /// The optional initial matrix and the result both map source to target. The output preserves curvature and
        /// rotates the normals. On nonconvergence, the output is unchanged and the result contains identity and infinity.
        /// </remarks>
        public static RegistrationResult IterativeClosestPointNonLinear(PointCloudPointNormal source,
            PointCloudPointNormal target, PointCloudPointNormal output, double maxCorrespondenceDistance,
            float curvatureWeight = 1, int maxIterations = 50, double transformationEpsilon = 1e-6,
            float[] initialTransform = null)
        {
            ValidateNonLinearOptions(maxCorrespondenceDistance, curvatureWeight, maxIterations, transformationEpsilon);
            ValidateInitialTransform(initialTransform);
            var transform = new float[16];
            int status = cloudAlignIcpNonLinear(CloudAlgorithmInterop.GetPointer(source, nameof(source)),
                CloudAlgorithmInterop.GetPointer(target, nameof(target)), CloudAlgorithmInterop.GetPointer(output, nameof(output)),
                maxIterations, maxCorrespondenceDistance, transformationEpsilon, curvatureWeight, initialTransform,
                transform, out double fitness);
            GC.KeepAlive(source);
            GC.KeepAlive(target);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, nameof(IterativeClosestPointNonLinear));
            return new RegistrationResult(status == 1, transform, fitness);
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

        /// <summary>Finds a coarse source-to-target pose from FPFH features without an initial transform.</summary>
        /// <param name="source">The XYZ cloud to align.</param>
        /// <param name="target">The XYZ cloud to align to.</param>
        /// <param name="output">Receives the aligned source on convergence. It is unchanged on failure.</param>
        /// <param name="normalRadius">Radius for estimating normals in each cloud.</param>
        /// <param name="featureRadius">Radius for computing FPFH. It must be greater than the normal radius.</param>
        /// <param name="maxCorrespondenceDistance">Maximum distance for a transformed source point to count as an inlier.</param>
        /// <param name="maxIterations">Maximum number of pose hypotheses to evaluate.</param>
        /// <param name="numberOfSamples">Number of source points sampled per hypothesis. At least three.</param>
        /// <param name="correspondenceRandomness">Number of nearest target descriptors to consider per sample.</param>
        /// <param name="similarityThreshold">Minimum polygon edge-length similarity in [0, 1).</param>
        /// <param name="inlierFraction">Minimum fraction of source points that must be inliers, in (0, 1].</param>
        /// <returns>The coarse pose and fitness, or an identity matrix and positive infinity if no pose is accepted.</returns>
        public static RegistrationResult SampleConsensusPrerejective(PointCloudXYZ source, PointCloudXYZ target,
            PointCloudXYZ output, double normalRadius, double featureRadius, double maxCorrespondenceDistance,
            int maxIterations = 5000, int numberOfSamples = 3, int correspondenceRandomness = 5,
            float similarityThreshold = 0.9f, float inlierFraction = 0.25f)
        {
            CloudAlgorithmInterop.Positive(normalRadius, nameof(normalRadius));
            CloudAlgorithmInterop.Positive(featureRadius, nameof(featureRadius));
            CloudAlgorithmInterop.Positive(maxCorrespondenceDistance, nameof(maxCorrespondenceDistance));
            if (featureRadius <= normalRadius)
                throw new ArgumentOutOfRangeException(nameof(featureRadius), "The feature radius must exceed the normal radius.");
            if (maxIterations <= 0)
                throw new ArgumentOutOfRangeException(nameof(maxIterations));
            if (numberOfSamples < 3)
                throw new ArgumentOutOfRangeException(nameof(numberOfSamples));
            if (correspondenceRandomness < 1)
                throw new ArgumentOutOfRangeException(nameof(correspondenceRandomness));
            if (!(similarityThreshold >= 0 && similarityThreshold < 1))
                throw new ArgumentOutOfRangeException(nameof(similarityThreshold));
            if (!(inlierFraction > 0 && inlierFraction <= 1))
                throw new ArgumentOutOfRangeException(nameof(inlierFraction));

            return Align(source, target, output, (IntPtr from, IntPtr to, IntPtr aligned, float[] matrix, out double score) =>
                cloudAlignPrerejective(from, to, aligned, normalRadius, featureRadius, maxCorrespondenceDistance,
                    maxIterations, numberOfSamples, correspondenceRandomness, similarityThreshold, inlierFraction,
                    matrix, out score), nameof(SampleConsensusPrerejective));
        }

        /// <summary>
        /// Estimates a coarse pose from FPFH, then refines that pose with point-to-point ICP.
        /// If either stage fails to converge, the output is unchanged and the result contains identity and positive infinity.
        /// </summary>
        public static RegistrationResult PrerejectiveThenIcp(PointCloudXYZ source, PointCloudXYZ target,
            PointCloudXYZ output, double normalRadius, double featureRadius, double maxCorrespondenceDistance,
            double icpMaxCorrespondenceDistance, int maxIterations = 5000, int numberOfSamples = 3,
            int correspondenceRandomness = 5, float similarityThreshold = 0.9f, float inlierFraction = 0.25f,
            int icpMaxIterations = 50, double icpTransformationEpsilon = 1e-6)
        {
            CloudAlgorithmInterop.Positive(icpMaxCorrespondenceDistance, nameof(icpMaxCorrespondenceDistance));
            CloudAlgorithmInterop.Positive(icpTransformationEpsilon, nameof(icpTransformationEpsilon));
            if (icpMaxIterations <= 0)
                throw new ArgumentOutOfRangeException(nameof(icpMaxIterations));
            CloudAlgorithmInterop.GetPointer(output, nameof(output));

            using (var staged = new PointCloudXYZ())
            {
                var coarse = SampleConsensusPrerejective(source, target, staged, normalRadius, featureRadius,
                    maxCorrespondenceDistance, maxIterations, numberOfSamples, correspondenceRandomness,
                    similarityThreshold, inlierFraction);
                if (!coarse.Converged)
                    return coarse;

                var refined = IterativeClosestPoint(source, target, staged, icpMaxCorrespondenceDistance,
                    icpMaxIterations, icpTransformationEpsilon, coarse.Transformation);
                if (!refined.Converged)
                {
                    return new RegistrationResult(false, new float[]
                    {
                        1, 0, 0, 0,
                        0, 1, 0, 0,
                        0, 0, 1, 0,
                        0, 0, 0, 1
                    }, double.PositiveInfinity);
                }

                Transforms.Apply(source, output, refined.Transformation);
                return refined;
            }
        }

        internal static void ValidateNonLinearOptions(double maxCorrespondenceDistance, float curvatureWeight,
            int maxIterations, double transformationEpsilon)
        {
            CloudAlgorithmInterop.Positive(maxCorrespondenceDistance, nameof(maxCorrespondenceDistance));
            if (!(curvatureWeight >= 0) || float.IsInfinity(curvatureWeight))
                throw new ArgumentOutOfRangeException(nameof(curvatureWeight), "The weight must be finite and nonnegative.");
            ValidateOptions(maxIterations, transformationEpsilon, null);
        }

        private static void ValidateOptions(int maxIterations, double transformationEpsilon, float[] initialTransform)
        {
            if (maxIterations <= 0)
                throw new ArgumentOutOfRangeException(nameof(maxIterations));
            CloudAlgorithmInterop.Positive(transformationEpsilon, nameof(transformationEpsilon));
            ValidateInitialTransform(initialTransform);
        }

        internal static void ValidateInitialTransform(float[] initialTransform)
        {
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
