using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>Clustered model-to-scene correspondences and per-cluster 4x4 transforms.</summary>
    public sealed class GroupingResult
    {
        internal GroupingResult(Correspondence[][] clusters, float[][] transformations)
        {
            Clusters = clusters;
            Transformations = transformations;
        }

        public Correspondence[][] Clusters { get; }
        public float[][] Transformations { get; }
    }

    /// <summary>Hough3D and geometric-consistency correspondence grouping.</summary>
    public static partial class Recognition
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int hough3DGrouping(
            IntPtr model, IntPtr modelNormals, IntPtr scene, IntPtr sceneNormals,
            [In] int[] query, [In] int[] match, [In] float[] distances, int correspondenceCount,
            double rfRadius, double houghThreshold,
            [Out] int[] offsets, int offsetCapacity,
            [Out] int[] clusterQuery, [Out] int[] clusterMatch, [Out] float[] clusterDistances,
            int correspondenceCapacity,
            [Out] float[] transforms, int transformCapacity);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int hough3DGroupingWithFrames(
            IntPtr model, [In] float[] modelFrames, IntPtr scene, [In] float[] sceneFrames,
            [In] int[] query, [In] int[] match, [In] float[] distances, int correspondenceCount,
            double binSize, double houghThreshold,
            [Out] int[] offsets, int offsetCapacity,
            [Out] int[] clusterQuery, [Out] int[] clusterMatch, [Out] float[] clusterDistances,
            int correspondenceCapacity,
            [Out] float[] transforms, int transformCapacity);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int geometricConsistencyGrouping(
            IntPtr model, IntPtr scene,
            [In] int[] query, [In] int[] match, [In] float[] distances, int correspondenceCount,
            double gcSize, int gcThreshold,
            [Out] int[] offsets, int offsetCapacity,
            [Out] int[] clusterQuery, [Out] int[] clusterMatch, [Out] float[] clusterDistances,
            int correspondenceCapacity,
            [Out] float[] transforms, int transformCapacity);

        /// <summary>Groups correspondences with PCL Hough3DGrouping; BOARD frames are computed internally.</summary>
        public static GroupingResult Hough3DGrouping(
            PointCloudXYZ model, PointCloudNormal modelNormals,
            PointCloudXYZ scene, PointCloudNormal sceneNormals,
            IReadOnlyList<Correspondence> correspondences,
            double rfRadius, double houghThreshold = 5.0)
        {
            if (model == null) throw new ArgumentNullException(nameof(model));
            if (modelNormals == null) throw new ArgumentNullException(nameof(modelNormals));
            if (scene == null) throw new ArgumentNullException(nameof(scene));
            if (sceneNormals == null) throw new ArgumentNullException(nameof(sceneNormals));
            if (correspondences == null) throw new ArgumentNullException(nameof(correspondences));
            if (modelNormals.Size != model.Size)
                throw new ArgumentException("The model normal cloud must match the model size.", nameof(modelNormals));
            if (sceneNormals.Size != scene.Size)
                throw new ArgumentException("The scene normal cloud must match the scene size.", nameof(sceneNormals));
            if (!(rfRadius > 0) || double.IsInfinity(rfRadius))
                throw new ArgumentOutOfRangeException(nameof(rfRadius));
            if (!(houghThreshold > 0) || double.IsInfinity(houghThreshold))
                throw new ArgumentOutOfRangeException(nameof(houghThreshold));

            return GroupHough(model, modelNormals, null, scene, sceneNormals, null, correspondences, rfRadius, houghThreshold);
        }

        /// <summary>Votes with precomputed BOARD frames. Correspondence indices refer to the keypoint clouds.</summary>
        public static GroupingResult Hough3DGrouping(
            PointCloudXYZ model, ReferenceFrame[] modelFrames, PointCloudXYZ scene, ReferenceFrame[] sceneFrames,
            IReadOnlyList<Correspondence> correspondences, double binSize, double houghThreshold = 5.0)
        {
            if (model == null) throw new ArgumentNullException(nameof(model));
            if (scene == null) throw new ArgumentNullException(nameof(scene));
            if (correspondences == null) throw new ArgumentNullException(nameof(correspondences));
            CloudAlgorithmInterop.Positive(binSize, nameof(binSize));
            CloudAlgorithmInterop.Positive(houghThreshold, nameof(houghThreshold));
            return GroupHough(model, null, Flatten(modelFrames, model.Size), scene, null, Flatten(sceneFrames, scene.Size),
                correspondences, binSize, houghThreshold);
        }

        private static float[] Flatten(ReferenceFrame[] frames, int count)
        {
            if (frames == null) throw new ArgumentNullException(nameof(frames));
            if (frames.Length != count) throw new ArgumentException("Provide one frame per keypoint.", nameof(frames));
            var values = new float[checked(count * 9)];
            int i = 0;
            foreach (var frame in frames)
            {
                values[i++] = frame.XAxisX; values[i++] = frame.XAxisY; values[i++] = frame.XAxisZ;
                values[i++] = frame.YAxisX; values[i++] = frame.YAxisY; values[i++] = frame.YAxisZ;
                values[i++] = frame.ZAxisX; values[i++] = frame.ZAxisY; values[i++] = frame.ZAxisZ;
            }
            return values;
        }

        private static GroupingResult GroupHough(PointCloudXYZ model, PointCloudNormal modelNormals, float[] modelFrames,
            PointCloudXYZ scene, PointCloudNormal sceneNormals, float[] sceneFrames,
            IReadOnlyList<Correspondence> correspondences, double radiusOrBinSize, double houghThreshold)
        {
            ValidateCorrespondences(correspondences, model.Size, scene.Size);
            var count = correspondences.Count;
            if (count == 0)
                return new GroupingResult(Array.Empty<Correspondence[]>(), Array.Empty<float[]>());

            var arrays = BuildCorrespondenceArrays(correspondences);
            var offsets = new int[count + 1];
            var clusterQuery = new int[count];
            var clusterMatch = new int[count];
            var clusterDistances = new float[count];
            var transforms = new float[checked(count * 16)];

            var clusterCount = modelFrames == null
                ? hough3DGrouping(
                    model.PointCloudXYZPointer, modelNormals.PointCloudNormalPointer,
                    scene.PointCloudXYZPointer, sceneNormals.PointCloudNormalPointer,
                    arrays.Query, arrays.Match, arrays.Distances, count,
                    radiusOrBinSize, houghThreshold,
                    offsets, offsets.Length,
                    clusterQuery, clusterMatch, clusterDistances, count,
                    transforms, transforms.Length)
                : hough3DGroupingWithFrames(
                    model.PointCloudXYZPointer, modelFrames,
                    scene.PointCloudXYZPointer, sceneFrames,
                    arrays.Query, arrays.Match, arrays.Distances, count,
                    radiusOrBinSize, houghThreshold,
                    offsets, offsets.Length,
                    clusterQuery, clusterMatch, clusterDistances, count,
                    transforms, transforms.Length);

            GC.KeepAlive(model);
            GC.KeepAlive(modelNormals);
            GC.KeepAlive(scene);
            GC.KeepAlive(sceneNormals);
            if (clusterCount < 0)
                throw new InvalidOperationException("Hough3D grouping failed.");
            return BuildResult(clusterCount, offsets, clusterQuery, clusterMatch, clusterDistances, transforms);
        }

        /// <summary>Groups correspondences with PCL GeometricConsistencyGrouping.</summary>
        public static GroupingResult GeometricConsistencyGrouping(
            PointCloudXYZ model, PointCloudXYZ scene,
            IReadOnlyList<Correspondence> correspondences,
            double gcSize = 0.005, int gcThreshold = 3)
        {
            if (model == null) throw new ArgumentNullException(nameof(model));
            if (scene == null) throw new ArgumentNullException(nameof(scene));
            if (correspondences == null) throw new ArgumentNullException(nameof(correspondences));
            if (!(gcSize > 0) || double.IsInfinity(gcSize))
                throw new ArgumentOutOfRangeException(nameof(gcSize));
            if (gcThreshold < 3)
                throw new ArgumentOutOfRangeException(nameof(gcThreshold));
            ValidateCorrespondences(correspondences, model.Size, scene.Size);

            var count = correspondences.Count;
            if (count == 0)
                return new GroupingResult(Array.Empty<Correspondence[]>(), Array.Empty<float[]>());

            var arrays = BuildCorrespondenceArrays(correspondences);
            var offsets = new int[count + 1];
            var clusterQuery = new int[count];
            var clusterMatch = new int[count];
            var clusterDistances = new float[count];
            var transforms = new float[checked(count * 16)];

            var clusterCount = geometricConsistencyGrouping(
                model.PointCloudXYZPointer, scene.PointCloudXYZPointer,
                arrays.Query, arrays.Match, arrays.Distances, count,
                gcSize, gcThreshold,
                offsets, offsets.Length,
                clusterQuery, clusterMatch, clusterDistances, count,
                transforms, transforms.Length);

            GC.KeepAlive(model);
            GC.KeepAlive(scene);
            if (clusterCount < 0)
                throw new InvalidOperationException("Geometric consistency grouping failed.");
            return BuildResult(clusterCount, offsets, clusterQuery, clusterMatch, clusterDistances, transforms);
        }

        private static void ValidateCorrespondences(
            IReadOnlyList<Correspondence> correspondences, int modelSize, int sceneSize)
        {
            for (var i = 0; i < correspondences.Count; ++i)
            {
                var correspondence = correspondences[i];
                if (correspondence == null)
                    throw new ArgumentException("Correspondence " + i + " is null.", nameof(correspondences));
                if (correspondence.QueryIndex >= modelSize || correspondence.MatchIndex >= sceneSize)
                    throw new ArgumentException("Correspondence " + i + " is outside the model/scene range.");
            }
        }

        private static (int[] Query, int[] Match, float[] Distances) BuildCorrespondenceArrays(
            IReadOnlyList<Correspondence> correspondences)
        {
            var query = new int[correspondences.Count];
            var match = new int[correspondences.Count];
            var distances = new float[correspondences.Count];
            for (var i = 0; i < correspondences.Count; ++i)
            {
                query[i] = correspondences[i].QueryIndex;
                match[i] = correspondences[i].MatchIndex;
                distances[i] = correspondences[i].Distance;
            }
            return (query, match, distances);
        }

        private static GroupingResult BuildResult(
            int clusterCount, int[] offsets, int[] query, int[] match, float[] distances, float[] transforms)
        {
            var clusters = new Correspondence[clusterCount][];
            var transformations = new float[clusterCount][];
            for (var cluster = 0; cluster < clusterCount; ++cluster)
            {
                var start = offsets[cluster];
                var end = offsets[cluster + 1];
                var clusterCorrespondences = new Correspondence[end - start];
                for (var i = start; i < end; ++i)
                    clusterCorrespondences[i - start] = new Correspondence(query[i], match[i], distances[i]);
                clusters[cluster] = clusterCorrespondences;

                var matrix = new float[16];
                Array.Copy(transforms, cluster * 16, matrix, 0, 16);
                transformations[cluster] = matrix;
            }
            return new GroupingResult(clusters, transformations);
        }
    }
}
