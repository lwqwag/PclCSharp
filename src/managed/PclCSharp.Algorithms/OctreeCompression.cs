using System;
using System.IO;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>PCL online profiles. Coordinates are expressed in the input cloud's units.</summary>
    public enum OctreeCompressionProfile
    {
        /// <summary>One point per 0.01 voxel. Four bits per RGB channel.</summary>
        Low = 0,
        /// <summary>0.005 coordinate precision. Five bits per RGB channel.</summary>
        Medium = 1,
        /// <summary>0.0001 coordinate precision. Seven bits per RGB channel.</summary>
        High = 2
    }

    /// <summary>Encodes a sequence of clouds into individual PclCSharp frames containing PCL octree data.</summary>
    /// <remarks>Keep one encoder per sequence. Point order and alpha are not preserved.</remarks>
    public sealed class OctreePointCloudEncoder : IDisposable
    {
        private readonly OctreeCodec codec;

        public OctreePointCloudEncoder(OctreeCompressionProfile profile = OctreeCompressionProfile.Medium)
        {
            if (profile < OctreeCompressionProfile.Low || profile > OctreeCompressionProfile.High)
                throw new ArgumentOutOfRangeException(nameof(profile));
            Profile = profile;
            codec = new OctreeCodec(profile, false);
        }

        public OctreeCompressionProfile Profile { get; }

        public byte[] Encode(PointCloudXYZ input) => Encode(input, out _);
        public byte[] Encode(PointCloudXYZRGBA input) => Encode(input, out _);

        /// <summary>Encodes a nonempty XYZ cloud. A key frame can be decoded independently.</summary>
        public byte[] Encode(PointCloudXYZ input, out bool isKeyFrame)
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            return codec.Encode(input, input.PointCloudXYZPointer, false, out isKeyFrame);
        }

        /// <summary>Encodes XYZ and RGB. Decoded alpha is always 255.</summary>
        public byte[] Encode(PointCloudXYZRGBA input, out bool isKeyFrame)
        {
            if (input == null) throw new ArgumentNullException(nameof(input));
            return codec.Encode(input, input.PointCloudXYZRGBAPointer, true, out isKeyFrame);
        }

        /// <summary>Forces the next encoded frame to be a key frame.</summary>
        public void Reset() => codec.Reset();

        public void Dispose() => codec.Dispose();
    }

    /// <summary>Decodes trusted frames produced by OctreePointCloudEncoder in sequence.</summary>
    /// <remarks>Start with a key frame. The destination is replaced only on success.
    /// Invalid, out-of-order or mismatched frames throw InvalidDataException.</remarks>
    public sealed class OctreePointCloudDecoder : IDisposable
    {
        private readonly OctreeCodec codec = new OctreeCodec(OctreeCompressionProfile.Medium, true);

        public void Decode(byte[] frame, PointCloudXYZ output)
        {
            if (output == null) throw new ArgumentNullException(nameof(output));
            codec.Decode(frame, output, output.PointCloudXYZPointer, false);
        }

        public void Decode(byte[] frame, PointCloudXYZRGBA output)
        {
            if (output == null) throw new ArgumentNullException(nameof(output));
            codec.Decode(frame, output, output.PointCloudXYZRGBAPointer, true);
        }

        /// <summary>Discards the reference frame. Resume with any key frame.</summary>
        public void Reset() => codec.Reset();

        public void Dispose() => codec.Dispose();
    }

    internal sealed class OctreeCodec : IDisposable
    {
        [DllImport(CloudAlgorithmInterop.Library, ExactSpelling = true)]
        private static extern IntPtr octreeCodecCreate(int profile, int decoder);
        [DllImport(CloudAlgorithmInterop.Library, ExactSpelling = true)]
        private static extern void octreeCodecDestroy(IntPtr codec);
        [DllImport(CloudAlgorithmInterop.Library, ExactSpelling = true)]
        private static extern void octreeCodecReset(NativeSafeHandle codec);
        [DllImport(CloudAlgorithmInterop.Library, ExactSpelling = true)]
        private static extern int octreeCodecEncode(NativeSafeHandle codec, IntPtr input, int rgba,
            out IntPtr bytes, out int keyFrame);
        [DllImport(CloudAlgorithmInterop.Library, ExactSpelling = true)]
        private static extern int octreeCodecDecode(NativeSafeHandle codec, [In] byte[] bytes, int length,
            IntPtr output, int rgba);

        private readonly NativeSafeHandle handle;
        private readonly object sync = new object();

        internal OctreeCodec(OctreeCompressionProfile profile, bool decoder)
        {
            handle = new NativeSafeHandle(octreeCodecCreate((int)profile, decoder ? 1 : 0), octreeCodecDestroy);
            if (handle.IsInvalid) throw new InvalidOperationException("Cannot create the octree codec.");
        }

        internal byte[] Encode(object input, IntPtr pointer, bool rgba, out bool isKeyFrame)
        {
            lock (sync)
            {
                ThrowIfDisposed();
                int size = octreeCodecEncode(handle, pointer, rgba ? 1 : 0, out var data, out int key);
                GC.KeepAlive(input);
                if (size == -1)
                    throw new ArgumentException("Provide a nonempty cloud with finite coordinates inside the octree range.", nameof(input));
                CloudAlgorithmInterop.CheckStatus(size, "Octree encoding");
                var frame = new byte[size];
                Marshal.Copy(data, frame, 0, size);
                GC.KeepAlive(handle);
                isKeyFrame = key != 0;
                return frame;
            }
        }

        internal void Decode(byte[] frame, object output, IntPtr pointer, bool rgba)
        {
            if (frame == null) throw new ArgumentNullException(nameof(frame));
            lock (sync)
            {
                ThrowIfDisposed();
                int status = octreeCodecDecode(handle, frame, frame.Length, pointer, rgba ? 1 : 0);
                GC.KeepAlive(output);
                if (status != 0)
                    throw new InvalidDataException("Check the frame data, output type and frame sequence, or resume at a key frame.");
            }
        }

        internal void Reset()
        {
            lock (sync)
            {
                ThrowIfDisposed();
                octreeCodecReset(handle);
            }
        }

        private void ThrowIfDisposed()
        {
            if (handle.IsClosed) throw new ObjectDisposedException(nameof(OctreeCodec));
        }

        public void Dispose()
        {
            lock (sync) handle.Dispose();
        }
    }
}
