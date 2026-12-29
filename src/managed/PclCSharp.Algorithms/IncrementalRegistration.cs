using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>Registers successive point-and-normal frames in the first frame's coordinate system.</summary>
    public sealed class IncrementalRegistration : IDisposable
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr cloudCreateIncrementalRegistration();

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void cloudDeleteIncrementalRegistration(IntPtr state);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudRegisterIncrementalFrame(NativeSafeHandle state, IntPtr frame, IntPtr output,
            int maxIterations, double maxCorrespondenceDistance, double transformationEpsilon, float curvatureWeight,
            [In] float[] initialTransform, [Out] float[] transformToFirst, out double fitness);

        private readonly NativeSafeHandle handle;
        private readonly double maxCorrespondenceDistance;
        private readonly float curvatureWeight;
        private readonly int maxIterations;
        private readonly double transformationEpsilon;

        public IncrementalRegistration(double maxCorrespondenceDistance, float curvatureWeight = 1,
            int maxIterations = 50, double transformationEpsilon = 1e-6)
        {
            Registration.ValidateNonLinearOptions(maxCorrespondenceDistance, curvatureWeight, maxIterations,
                transformationEpsilon);
            handle = new NativeSafeHandle(cloudCreateIncrementalRegistration(), cloudDeleteIncrementalRegistration);
            if (handle.IsInvalid)
                throw new InvalidOperationException("Cannot create incremental registration.");
            this.maxCorrespondenceDistance = maxCorrespondenceDistance;
            this.curvatureWeight = curvatureWeight;
            this.maxIterations = maxIterations;
            this.transformationEpsilon = transformationEpsilon;
        }

        /// <summary>Aligns the frame to the last accepted frame and writes it in the first frame's coordinates.</summary>
        /// <param name="frame">The frame to register. A copy of an accepted frame is kept for the next call.</param>
        /// <param name="output">Receives aligned points and normals only on success.</param>
        /// <param name="initialTransform">Optional row-major transform from the new frame to the previous accepted frame.
        /// The first frame establishes an identity pose, independently of this guess.</param>
        /// <returns>The current-frame-to-first pose on success. On failure, returns the last accepted pose and infinity.
        /// Fitness measures the pairwise match against the previous frame and is zero for the first frame.</returns>
        public RegistrationResult AddFrame(PointCloudPointNormal frame, PointCloudPointNormal output,
            float[] initialTransform = null)
        {
            if (handle.IsClosed)
                throw new ObjectDisposedException(nameof(IncrementalRegistration));
            Registration.ValidateInitialTransform(initialTransform);
            var transform = new float[16];
            int status = cloudRegisterIncrementalFrame(handle, CloudAlgorithmInterop.GetPointer(frame, nameof(frame)),
                CloudAlgorithmInterop.GetPointer(output, nameof(output)), maxIterations, maxCorrespondenceDistance,
                transformationEpsilon, curvatureWeight, initialTransform, transform, out double fitness);
            GC.KeepAlive(frame);
            GC.KeepAlive(output);
            CloudAlgorithmInterop.CheckStatus(status, nameof(AddFrame));
            return new RegistrationResult(status == 1, transform, fitness);
        }

        public void Dispose() => handle.Dispose();
    }
}
