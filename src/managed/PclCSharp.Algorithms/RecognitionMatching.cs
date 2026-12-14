using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    public static partial class Recognition
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudMatchShot352([In] float[] model, int modelCount, [In] float[] scene,
            int sceneCount, double maxSquaredDistance, [Out] int[] modelRows, [Out] int[] sceneRows, [Out] float[] distances);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudVerifyHypotheses(IntPtr scene, [In] IntPtr[] aligned, int count,
            float resolution, float inlierThreshold, float normalRadius, float occlusionThreshold, int useOcclusion,
            float regularizer, float clutterRadius, float clutterRegularizer, int detectClutter,
            float occupancyResolution, [Out] byte[] mask);

        /// <summary>Finds the nearest valid model descriptor for each valid scene descriptor.</summary>
        /// <remarks>QueryIndex is the model row, MatchIndex is the scene row. Distance is squared L2
        /// and must be strictly below maxSquaredDistance. All-zero and nonfinite rows are skipped.</remarks>
        public static Correspondence[] MatchShot352(float[] modelDescriptors, float[] sceneDescriptors,
            double maxSquaredDistance = 0.25)
        {
            if (modelDescriptors == null) throw new ArgumentNullException(nameof(modelDescriptors));
            if (sceneDescriptors == null) throw new ArgumentNullException(nameof(sceneDescriptors));
            if (modelDescriptors.Length % Features.ShotBinCount != 0 || sceneDescriptors.Length % Features.ShotBinCount != 0)
                throw new ArgumentException("Each SHOT descriptor must contain exactly 352 bins.");
            CloudAlgorithmInterop.Positive(maxSquaredDistance, nameof(maxSquaredDistance));
            int n = sceneDescriptors.Length / Features.ShotBinCount;
            if (modelDescriptors.Length == 0 || n == 0) return Array.Empty<Correspondence>();
            var model = new int[n];
            var scene = new int[n];
            var distances = new float[n];
            int count = cloudMatchShot352(modelDescriptors, modelDescriptors.Length / Features.ShotBinCount,
                sceneDescriptors, n, maxSquaredDistance, model, scene, distances);
            CloudAlgorithmInterop.CheckStatus(count, nameof(MatchShot352));
            var matches = new Correspondence[count];
            for (int i = 0; i < count; ++i)
                matches[i] = new Correspondence(model[i], scene[i], distances[i]);
            return matches;
        }

        /// <summary>Jointly verifies model clouds already aligned to the scene, typically by ICP.</summary>
        /// <remarks>Returns a mask in candidate order. Occlusion reasoning requires camera coordinates with positive Z.
        /// Use the same units for all spatial thresholds and the cloud coordinates.</remarks>
        public static bool[] GlobalHypothesesVerification(PointCloudXYZ scene, IReadOnlyList<PointCloudXYZ> alignedModels,
            double inlierThreshold = 0.01, double resolution = 0.005, double normalRadius = 0.03,
            bool useOcclusion = false, double occlusionThreshold = 0.01, double regularizer = 1,
            bool detectClutter = true, double clutterRadius = 0.03, double clutterRegularizer = 5,
            double occupancyResolution = 0.01)
        {
            if (alignedModels == null) throw new ArgumentNullException(nameof(alignedModels));
            var target = CloudAlgorithmInterop.GetPointer(scene, nameof(scene));
            CloudAlgorithmInterop.Positive((float)inlierThreshold, nameof(inlierThreshold));
            CloudAlgorithmInterop.Positive((float)resolution, nameof(resolution));
            CloudAlgorithmInterop.Positive((float)normalRadius, nameof(normalRadius));
            CloudAlgorithmInterop.Positive((float)occlusionThreshold, nameof(occlusionThreshold));
            CloudAlgorithmInterop.Positive((float)clutterRadius, nameof(clutterRadius));
            CloudAlgorithmInterop.Positive((float)occupancyResolution, nameof(occupancyResolution));
            if (!(regularizer >= 0 && regularizer <= float.MaxValue)) throw new ArgumentOutOfRangeException(nameof(regularizer));
            if (!(clutterRegularizer >= 0 && clutterRegularizer <= float.MaxValue))
                throw new ArgumentOutOfRangeException(nameof(clutterRegularizer));
            int n = alignedModels.Count;
            if (n == 0) return Array.Empty<bool>();
            var owners = new PointCloudXYZ[n];
            var pointers = new IntPtr[n];
            for (int i = 0; i < n; ++i)
            {
                owners[i] = alignedModels[i];
                pointers[i] = CloudAlgorithmInterop.GetPointer(owners[i], nameof(alignedModels));
            }
            var mask = new byte[n];
            int status = cloudVerifyHypotheses(target, pointers, n, (float)resolution,
                (float)inlierThreshold, (float)normalRadius, (float)occlusionThreshold, useOcclusion ? 1 : 0,
                (float)regularizer, (float)clutterRadius, (float)clutterRegularizer, detectClutter ? 1 : 0,
                (float)occupancyResolution, mask);
            GC.KeepAlive(scene);
            GC.KeepAlive(owners);
            CloudAlgorithmInterop.CheckStatus(status, nameof(GlobalHypothesesVerification));
            return Array.ConvertAll(mask, value => value != 0);
        }
    }
}
