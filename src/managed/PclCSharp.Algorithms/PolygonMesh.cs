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
        private static extern int meshLoad(IntPtr handle, [MarshalAs(UnmanagedType.LPStr)] string path);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshSave(IntPtr handle, [MarshalAs(UnmanagedType.LPStr)] string path, int binary);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshVertexCount(IntPtr handle);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshCopyVerticesToCloud(IntPtr handle, IntPtr cloud);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshPolygonCount(IntPtr handle);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshPolygonSize(IntPtr handle, int index);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshCopyPolygon(IntPtr handle, int index, [Out] int[] indices, int capacity);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshSetVertices(IntPtr handle, IntPtr vertices);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshAddPolygon(IntPtr handle, [In] int[] indices, int count);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int meshClearPolygons(IntPtr handle);

        private IntPtr _handle;
        private bool _disposed;

        public PolygonMesh()
        {
            _handle = meshCreate();
            if (_handle == IntPtr.Zero)
                throw new InvalidOperationException("Failed to create the polygon mesh.");
        }

        ~PolygonMesh()
        {
            Dispose(false);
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
            Dispose(true);
            GC.SuppressFinalize(this);
        }

        private void Dispose(bool disposing)
        {
            if (_handle != IntPtr.Zero)
            {
                meshDestroy(_handle);
                _handle = IntPtr.Zero;
            }
            _disposed = true;
        }

        private void ThrowIfDisposed()
        {
            if (_disposed)
                throw new ObjectDisposedException(nameof(PolygonMesh));
        }
    }
}
