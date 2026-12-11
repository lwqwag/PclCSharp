using System;
using System.IO;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>
    /// PCL <c>PolygonMesh</c> wrapper: vertices plus polygon index lists,
    /// with OBJ, PLY and STL loading/saving.
    /// </summary>
    public sealed class PolygonMesh : IDisposable
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr meshCreate();

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void meshDestroy(IntPtr handle);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshLoad(NativeSafeHandle handle, [MarshalAs(UnmanagedType.LPStr)] string path);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshSave(NativeSafeHandle handle, [MarshalAs(UnmanagedType.LPStr)] string path, int binary);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshVertexCount(NativeSafeHandle handle);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshCopyVerticesToCloud(NativeSafeHandle handle, IntPtr cloud);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshPolygonCount(NativeSafeHandle handle);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshPolygonSize(NativeSafeHandle handle, int index);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshCopyPolygon(NativeSafeHandle handle, int index, [Out] int[] indices, int capacity);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshSetVertices(NativeSafeHandle handle, IntPtr vertices);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshAddPolygon(NativeSafeHandle handle, [In] int[] indices, int count);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshClearPolygons(NativeSafeHandle handle);

        private readonly NativeSafeHandle _handle;

        public PolygonMesh()
        {
            _handle = new NativeSafeHandle(meshCreate(), meshDestroy);
            if (_handle.IsInvalid)
                throw new InvalidOperationException("Failed to create the polygon mesh.");
        }

        internal PolygonMesh(IntPtr handle)
        {
            _handle = new NativeSafeHandle(handle, meshDestroy);
            if (_handle.IsInvalid)
                throw new InvalidOperationException("Failed to create the polygon mesh.");
        }

        public static PolygonMesh Load(string path)
        {
            if (path == null) throw new ArgumentNullException(nameof(path));
            var mesh = new PolygonMesh();
            if (meshLoad(mesh._handle, path) != 0)
            {
                mesh.Dispose();
                throw new IOException("Failed to load the mesh: " + path);
            }
            return mesh;
        }

        public void Save(string path, bool binary = true)
        {
            ThrowIfDisposed();
            if (path == null) throw new ArgumentNullException(nameof(path));
            if (meshSave(_handle, path, binary ? 1 : 0) != 0)
                throw new IOException("Failed to save the mesh: " + path);
        }

        public int VertexCount
        {
            get
            {
                ThrowIfDisposed();
                return meshVertexCount(_handle);
            }
        }

        public int PolygonCount
        {
            get
            {
                ThrowIfDisposed();
                return meshPolygonCount(_handle);
            }
        }

        /// <summary>Returns a copy of the mesh vertices as a new point cloud.</summary>
        public PointCloudXYZ GetVertices()
        {
            ThrowIfDisposed();
            var cloud = new PointCloudXYZ();
            if (meshCopyVerticesToCloud(_handle, cloud.PointCloudXYZPointer) != 0)
                throw new InvalidOperationException("Failed to read the mesh vertices.");
            return cloud;
        }

        public int[][] GetPolygons()
        {
            ThrowIfDisposed();
            var count = meshPolygonCount(_handle);
            if (count < 0)
                throw new InvalidOperationException("Failed to read the mesh polygons.");

            var polygons = new int[count][];
            for (var i = 0; i < count; ++i)
            {
                var size = meshPolygonSize(_handle, i);
                if (size < 0)
                    throw new InvalidOperationException("Failed to read polygon " + i + ".");
                var indices = new int[size];
                if (size > 0)
                {
                    var copied = meshCopyPolygon(_handle, i, indices, size);
                    if (copied < 0)
                        throw new InvalidOperationException("Failed to read polygon " + i + ".");
                    if (copied != size)
                        Array.Resize(ref indices, copied);
                }
                polygons[i] = indices;
            }
            return polygons;
        }

        public void SetVertices(PointCloudXYZ cloud)
        {
            ThrowIfDisposed();
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            if (meshSetVertices(_handle, cloud.PointCloudXYZPointer) != 0)
                throw new InvalidOperationException("Failed to set the mesh vertices.");
        }

        public void AddPolygon(int[] indices)
        {
            ThrowIfDisposed();
            if (indices == null) throw new ArgumentNullException(nameof(indices));
            if (indices.Length < 3)
                throw new ArgumentException("A polygon needs at least three vertices.", nameof(indices));

            var vertexCount = VertexCount;
            foreach (var index in indices)
            {
                if (index < 0 || index >= vertexCount)
                    throw new ArgumentOutOfRangeException(
                        nameof(indices), "Polygon index " + index + " is outside the vertex range.");
            }

            if (meshAddPolygon(_handle, indices, indices.Length) != 0)
                throw new ArgumentException("The polygon contains invalid vertex indices.", nameof(indices));
        }

        public void ClearPolygons()
        {
            ThrowIfDisposed();
            if (meshClearPolygons(_handle) != 0)
                throw new InvalidOperationException("Failed to clear the mesh polygons.");
        }

        public void Dispose()
        {
            _handle.Dispose();
        }

        private void ThrowIfDisposed()
        {
            if (_handle.IsClosed)
                throw new ObjectDisposedException(nameof(PolygonMesh));
        }
    }
}
