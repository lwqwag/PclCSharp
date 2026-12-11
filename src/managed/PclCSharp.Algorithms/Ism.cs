using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>Managed container for a 153-bin PCL histogram (spin-image/ISM feature size).</summary>
    public sealed class Histogram153
    {
        public const int BinCount = 153;

        public Histogram153()
        {
            Bins = new float[BinCount];
        }

        public float[] Bins { get; }
    }

    /// <summary>An ISM vote peak.</summary>
    public readonly struct IsmPeak
    {
        public IsmPeak(float x, float y, float z, float density, int classId)
        {
            X = x;
            Y = y;
            Z = z;
            Density = density;
            ClassId = classId;
        }

        public float X { get; }
        public float Y { get; }
        public float Z { get; }
        public float Density { get; }
        public int ClassId { get; }
    }

    /// <summary>A trained PCL ISM model, loadable from and saveable to disk.</summary>
    public sealed class IsmModel : IDisposable
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr ismModelLoad([MarshalAs(UnmanagedType.LPStr)] string path);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int ismModelSave(NativeSafeHandle model, [MarshalAs(UnmanagedType.LPStr)] string path);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void ismModelDestroy(IntPtr model);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int ismModelNumberOfClasses(NativeSafeHandle model);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int ismModelNumberOfVisualWords(NativeSafeHandle model);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int ismModelNumberOfClusters(NativeSafeHandle model);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int ismModelDescriptorDimension(NativeSafeHandle model);

        private readonly NativeSafeHandle _handle;

        internal IsmModel(IntPtr handle)
        {
            _handle = new NativeSafeHandle(handle, ismModelDestroy);
            if (_handle.IsInvalid)
                throw new InvalidOperationException("Failed to create the ISM model.");
        }

        internal NativeSafeHandle Handle
        {
            get
            {
                ThrowIfDisposed();
                return _handle;
            }
        }

        public static IsmModel Load(string path)
        {
            if (path == null) throw new ArgumentNullException(nameof(path));
            var handle = ismModelLoad(path);
            if (handle == IntPtr.Zero)
                throw new IOException("Failed to load the ISM model: " + path);
            return new IsmModel(handle);
        }

        public void Save(string path)
        {
            ThrowIfDisposed();
            if (path == null) throw new ArgumentNullException(nameof(path));
            if (ismModelSave(_handle, path) != 0)
                throw new IOException("Failed to save the ISM model: " + path);
        }

        public int NumberOfClasses { get { ThrowIfDisposed(); return ismModelNumberOfClasses(_handle); } }
        public int NumberOfVisualWords { get { ThrowIfDisposed(); return ismModelNumberOfVisualWords(_handle); } }
        public int NumberOfClusters { get { ThrowIfDisposed(); return ismModelNumberOfClusters(_handle); } }
        public int DescriptorDimension { get { ThrowIfDisposed(); return ismModelDescriptorDimension(_handle); } }

        public void Dispose()
        {
            _handle.Dispose();
        }

        private void ThrowIfDisposed()
        {
            if (_handle.IsClosed)
                throw new ObjectDisposedException(nameof(IsmModel));
        }
    }

    /// <summary>Votes produced by ISM classification.</summary>
    public sealed class IsmVoteList : IDisposable
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void ismVoteDestroy(IntPtr votes);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int ismVoteCount(NativeSafeHandle votes);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int ismVoteFindPeaks(
            NativeSafeHandle votes, int classId, double radius, double sigma,
            [Out] float[] output, int capacity);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern double ismVoteDensity(
            NativeSafeHandle votes, double x, double y, double z, double sigma);

        private readonly NativeSafeHandle _handle;

        internal IsmVoteList(IntPtr handle)
        {
            _handle = new NativeSafeHandle(handle, ismVoteDestroy);
            if (_handle.IsInvalid)
                throw new InvalidOperationException("Failed to create the ISM vote list.");
        }

        public int VoteCount
        {
            get
            {
                ThrowIfDisposed();
                var count = ismVoteCount(_handle);
                return count < 0 ? 0 : count;
            }
        }

        public IsmPeak[] FindStrongestPeaks(int classId, double radius, double sigma)
        {
            ThrowIfDisposed();
            if (classId < 0) throw new ArgumentOutOfRangeException(nameof(classId));
            if (!(radius > 0) || double.IsInfinity(radius))
                throw new ArgumentOutOfRangeException(nameof(radius));
            if (!(sigma > 0) || double.IsInfinity(sigma))
                throw new ArgumentOutOfRangeException(nameof(sigma));

            var voteCount = VoteCount;
            if (voteCount == 0)
                return Array.Empty<IsmPeak>();

            var values = new float[checked(voteCount * 5)];
            var count = ismVoteFindPeaks(_handle, classId, radius, sigma, values, values.Length);
            if (count < 0)
                throw new InvalidOperationException("Failed to find ISM peaks.");

            var peaks = new IsmPeak[count];
            for (var i = 0; i < count; ++i)
            {
                var offset = i * 5;
                peaks[i] = new IsmPeak(
                    values[offset], values[offset + 1], values[offset + 2],
                    values[offset + 3], (int)values[offset + 4]);
            }
            return peaks;
        }

        public double GetDensityAtPoint(double x, double y, double z, double sigma)
        {
            ThrowIfDisposed();
            if (!(sigma > 0) || double.IsInfinity(sigma))
                throw new ArgumentOutOfRangeException(nameof(sigma));
            return ismVoteDensity(_handle, x, y, z, sigma);
        }

        public void Dispose()
        {
            _handle.Dispose();
        }

        private void ThrowIfDisposed()
        {
            if (_handle.IsClosed)
                throw new ObjectDisposedException(nameof(IsmVoteList));
        }
    }

    /// <summary>PCL Implicit Shape Model training and classification.</summary>
    public static class ImplicitShapeModel
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr ismTrainerCreate();

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void ismTrainerDestroy(IntPtr trainer);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int ismTrainerAdd(
            IntPtr trainer, IntPtr cloud, IntPtr normals, int classId);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int ismTrainerSetParameters(
            IntPtr trainer, double samplingSize, double featureRadius, int numberOfClusters);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr ismTrainerTrain(IntPtr trainer);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr ismClassify(
            NativeSafeHandle model, IntPtr cloud, IntPtr normals, int classOfInterest, double featureRadius);

        public static IsmModel Train(
            IReadOnlyList<PointCloudXYZ> clouds,
            IReadOnlyList<PointCloudNormal> normals,
            IReadOnlyList<int> classes,
            double samplingSize = 0.03,
            double featureRadius = 0.05,
            int numberOfClusters = 0)
        {
            if (clouds == null) throw new ArgumentNullException(nameof(clouds));
            if (normals == null) throw new ArgumentNullException(nameof(normals));
            if (classes == null) throw new ArgumentNullException(nameof(classes));
            if (clouds.Count == 0) throw new ArgumentException("At least one training cloud is required.", nameof(clouds));
            if (normals.Count != clouds.Count || classes.Count != clouds.Count)
                throw new ArgumentException("Clouds, normals and classes must have the same count.");
            if (!(samplingSize > 0) || double.IsInfinity(samplingSize))
                throw new ArgumentOutOfRangeException(nameof(samplingSize));
            if (!(featureRadius > 0) || double.IsInfinity(featureRadius))
                throw new ArgumentOutOfRangeException(nameof(featureRadius));
            if (numberOfClusters < 0)
                throw new ArgumentOutOfRangeException(nameof(numberOfClusters));

            var trainer = ismTrainerCreate();
            if (trainer == IntPtr.Zero)
                throw new InvalidOperationException("Failed to create the ISM trainer.");

            try
            {
                for (var i = 0; i < clouds.Count; ++i)
                {
                    if (clouds[i] == null) throw new ArgumentException("Training cloud " + i + " is null.");
                    if (normals[i] == null) throw new ArgumentException("Training normal cloud " + i + " is null.");
                    if (normals[i].Size != clouds[i].Size)
                        throw new ArgumentException("Training normals " + i + " do not match the cloud size.");

                    var status = ismTrainerAdd(
                        trainer, clouds[i].PointCloudXYZPointer,
                        normals[i].PointCloudNormalPointer, classes[i]);
                    GC.KeepAlive(clouds[i]);
                    GC.KeepAlive(normals[i]);
                    CloudAlgorithmInterop.CheckStatus(status, nameof(Train));
                }

                var parameterStatus = ismTrainerSetParameters(
                    trainer, samplingSize, featureRadius, numberOfClusters);
                CloudAlgorithmInterop.CheckStatus(parameterStatus, nameof(Train));

                var model = ismTrainerTrain(trainer);
                if (model == IntPtr.Zero)
                    throw new InvalidOperationException("ISM training failed; check the training data and parameters.");
                return new IsmModel(model);
            }
            finally
            {
                ismTrainerDestroy(trainer);
            }
        }

        public static IsmVoteList Classify(
            IsmModel model, PointCloudXYZ cloud, PointCloudNormal normals,
            int classOfInterest, double featureRadius = 0.05)
        {
            if (model == null) throw new ArgumentNullException(nameof(model));
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            if (normals == null) throw new ArgumentNullException(nameof(normals));
            if (classOfInterest < 0) throw new ArgumentOutOfRangeException(nameof(classOfInterest));
            if (normals.Size != cloud.Size)
                throw new ArgumentException("The normal cloud must match the scene size.", nameof(normals));
            if (!(featureRadius > 0) || double.IsInfinity(featureRadius))
                throw new ArgumentOutOfRangeException(nameof(featureRadius));

            var votes = ismClassify(
                model.Handle, cloud.PointCloudXYZPointer,
                normals.PointCloudNormalPointer, classOfInterest, featureRadius);
            GC.KeepAlive(model);
            GC.KeepAlive(cloud);
            GC.KeepAlive(normals);
            if (votes == IntPtr.Zero)
                throw new InvalidOperationException("ISM classification failed.");
            return new IsmVoteList(votes);
        }
    }
}
