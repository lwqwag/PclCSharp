using System;
using System.Runtime.InteropServices;
using PointCloudSharp;
using static PclCSharp.VisualizationWindow;

namespace PclCSharp
{
    public enum ViewerMouseEvent { Move = 1, Press, Release, ScrollDown, ScrollUp, DoubleClick }
    public enum ViewerMouseButton { None, Left, Middle, Right, Scroll }

    /// <summary>Standalone PCL window. Use and dispose on the creating thread.</summary>
    public sealed class PCLVisualizer : IDisposable
    {
        private const string Library = CloudAlgorithmInterop.Library;
        private readonly VisualizationWindow window;
        private bool stopped;

        [StructLayout(LayoutKind.Sequential, CharSet = CharSet.Ansi)]
        private struct Input
        {
            internal int Type, Button, X, Y;
            [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 64)]
            internal string Key;
        }

        [DllImport(Library)] private static extern IntPtr visualizerCreate(string title);
        [DllImport(Library)] private static extern void visualizerDestroy(IntPtr scene);
        [DllImport(Library)] private static extern int visualizerSpinOnce(IntPtr scene, int milliseconds, int redraw);
        [DllImport(Library)] private static extern int visualizerReadInput(IntPtr scene, out Input input);
        [DllImport(Library)] private static extern int visualizerViewport(IntPtr scene, double x0, double y0, double x1, double y1);
        [DllImport(Library)] private static extern int visualizerBackground(IntPtr scene, double r, double g, double b, int viewport);
        [DllImport(Library)] private static extern int visualizerAxes(IntPtr scene, double scale, string id, int viewport);
        [DllImport(Library)] private static extern int visualizerResetCamera(IntPtr scene);
        [DllImport(Library)]
        private static extern int visualizerCamera(IntPtr scene, double x, double y, double z,
            double targetX, double targetY, double targetZ, double upX, double upY, double upZ, int viewport);
        [DllImport(Library)] private static extern int visualizerCameraPose(IntPtr scene, int viewport, [Out] float[] pose);
        [DllImport(Library)] private static extern int visualizerCloud(IntPtr scene, IntPtr cloud, string id, int viewport, int update);
        [DllImport(Library)] private static extern int visualizerRgbCloud(IntPtr scene, IntPtr cloud, string id, int viewport, int update);
        [DllImport(Library)] private static extern int visualizerNormals(IntPtr scene, IntPtr cloud, IntPtr normals, int level, float scale, string id, int viewport);
        [DllImport(Library)] private static extern int visualizerPointSize(IntPtr scene, double size, string id, int viewport);
        [DllImport(Library)] private static extern int visualizerPointColor(IntPtr scene, double r, double g, double b, string id, int viewport);
        [DllImport(Library)] private static extern int visualizerRemove(IntPtr scene, string id, int viewport, int shape);
        [DllImport(Library)] private static extern int visualizerText(IntPtr scene, string text, int x, int y, string id, int viewport, int update);
        [DllImport(Library)] private static extern int visualizerLine(IntPtr scene, float x, float y, float z, float x2, float y2, float z2, string id, int viewport);
        [DllImport(Library)] private static extern int visualizerSphere(IntPtr scene, float x, float y, float z, double radius, string id, int viewport);
        [DllImport(Library)] private static extern int visualizerPlane(IntPtr scene, float a, float b, float c, float d, string id, int viewport);
        [DllImport(Library)]
        private static extern int visualizerCone(IntPtr scene, float x, float y, float z,
            float dx, float dy, float dz, float angleDegrees, string id, int viewport);

        public PCLVisualizer(string title = "PCL Visualizer")
        {
            window = new VisualizationWindow(title, visualizerCreate, visualizerDestroy);
        }

        /// <summary>Key symbol and pressed state. Raised during Spin or SpinOnce.</summary>
        public event Action<string, bool> Keyboard;
        /// <summary>Event, button, X and Y in VTK window coordinates.</summary>
        public event Action<ViewerMouseEvent, ViewerMouseButton, int, int> Mouse;

        public bool WasStopped => stopped;

        public void SpinOnce(int milliseconds = 1, bool forceRedraw = true)
        {
            if (milliseconds < 1) throw new ArgumentOutOfRangeException(nameof(milliseconds));
            stopped = Success(visualizerSpinOnce(window.Handle, milliseconds, forceRedraw ? 1 : 0));
            while (!stopped && Success(visualizerReadInput(window.Handle, out var input)))
            {
                if (input.Type == 0) Keyboard?.Invoke(input.Key, input.Button != 0);
                else Mouse?.Invoke((ViewerMouseEvent)input.Type, (ViewerMouseButton)input.Button, input.X, input.Y);
            }
        }

        public void Spin()
        {
            while (!stopped) SpinOnce(16, false);
        }

        public void Dispose()
        {
            window.Dispose();
            stopped = true;
        }

        private static void Unit(double value, string name)
        {
            if (!(value >= 0 && value <= 1)) throw new ArgumentOutOfRangeException(name);
        }

        /// <summary>Normalized rectangle with origin at the lower left. Viewport 0 targets all views.</summary>
        public int CreateViewPort(double xMin, double yMin, double xMax, double yMax)
        {
            Unit(xMin, nameof(xMin));
            Unit(yMin, nameof(yMin));
            Unit(xMax, nameof(xMax));
            Unit(yMax, nameof(yMax));
            if (xMin >= xMax || yMin >= yMax) throw new ArgumentException("A viewport must have positive area.");
            return Check(visualizerViewport(window.Handle, xMin, yMin, xMax, yMax));
        }

        public void SetBackgroundColor(double r, double g, double b, int viewport = 0)
        {
            Unit(r, nameof(r));
            Unit(g, nameof(g));
            Unit(b, nameof(b));
            Check(visualizerBackground(window.Handle, r, g, b, viewport));
        }

        public void AddCoordinateSystem(double scale = 1, string id = "reference", int viewport = 0)
        {
            CloudAlgorithmInterop.Positive(scale, nameof(scale));
            Check(visualizerAxes(window.Handle, scale, Name(id), viewport));
        }

        public void ResetCamera() => Check(visualizerResetCamera(window.Handle));

        public void SetCameraPosition(double x, double y, double z, double targetX, double targetY, double targetZ,
            double upX, double upY, double upZ, int viewport = 0)
            => Check(visualizerCamera(window.Handle, x, y, z, targetX, targetY, targetZ, upX, upY, upZ, viewport));

        /// <summary>Reads the row-major 4x4 transform from the camera frame into the point cloud frame.</summary>
        /// <remarks>The optical axes point right, down and forward. Viewport 0 reads the first viewport.</remarks>
        public float[] GetCameraPose(int viewport = 0)
        {
            if (viewport < 0) throw new ArgumentOutOfRangeException(nameof(viewport));
            var pose = new float[16];
            Check(visualizerCameraPose(window.Handle, viewport, pose));
            return pose;
        }

        public bool AddPointCloud(PointCloudXYZ cloud, string id = "cloud", int viewport = 0)
            => SetCloud(cloud, id, viewport, false);

        public bool AddPointCloud(PointCloudXYZRGB cloud, string id = "cloud", int viewport = 0)
            => SetCloud(cloud, id, viewport, false);

        public bool UpdatePointCloud(PointCloudXYZ cloud, string id = "cloud") => SetCloud(cloud, id, 0, true);
        public bool UpdatePointCloud(PointCloudXYZRGB cloud, string id = "cloud") => SetCloud(cloud, id, 0, true);

        private bool SetCloud(PointCloudXYZ cloud, string id, int viewport, bool update)
        {
            int status = visualizerCloud(window.Handle, CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud)),
                Name(id), viewport, update ? 1 : 0);
            GC.KeepAlive(cloud);
            return Success(status);
        }

        private bool SetCloud(PointCloudXYZRGB cloud, string id, int viewport, bool update)
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            int status = visualizerRgbCloud(window.Handle, cloud.PointCloudXYZRGBPointer, Name(id), viewport, update ? 1 : 0);
            GC.KeepAlive(cloud);
            return Success(status);
        }

        public bool AddPointCloudNormals(PointCloudXYZ cloud, PointCloudNormal normals, int level = 100,
            float scale = 0.02f, string id = "normals", int viewport = 0)
        {
            if (normals == null) throw new ArgumentNullException(nameof(normals));
            if (level < 1) throw new ArgumentOutOfRangeException(nameof(level));
            CloudAlgorithmInterop.Positive(scale, nameof(scale));
            int status = visualizerNormals(window.Handle, CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud)),
                normals.PointCloudNormalPointer, level, scale, Name(id), viewport);
            GC.KeepAlive(cloud);
            GC.KeepAlive(normals);
            return Success(status);
        }

        public bool SetPointSize(double size, string id = "cloud", int viewport = 0)
        {
            CloudAlgorithmInterop.Positive(size, nameof(size));
            return Success(visualizerPointSize(window.Handle, size, Name(id), viewport));
        }

        public bool SetPointColor(double r, double g, double b, string id = "cloud", int viewport = 0)
        {
            Unit(r, nameof(r));
            Unit(g, nameof(g));
            Unit(b, nameof(b));
            return Success(visualizerPointColor(window.Handle, r, g, b, Name(id), viewport));
        }

        public bool AddText(string text, int x, int y, string id = "text", int viewport = 0)
            => Success(visualizerText(window.Handle, Name(text), x, y, Name(id), viewport, 0));

        public bool UpdateText(string text, int x, int y, string id = "text")
            => Success(visualizerText(window.Handle, Name(text), x, y, Name(id), 0, 1));

        public bool AddLine(float x, float y, float z, float x2, float y2, float z2, string id = "line", int viewport = 0)
            => Success(visualizerLine(window.Handle, x, y, z, x2, y2, z2, Name(id), viewport));

        public bool AddSphere(float x, float y, float z, double radius, string id = "sphere", int viewport = 0)
        {
            CloudAlgorithmInterop.Positive(radius, nameof(radius));
            return Success(visualizerSphere(window.Handle, x, y, z, radius, Name(id), viewport));
        }

        public bool AddPlane(float a, float b, float c, float d, string id = "plane", int viewport = 0)
            => Success(visualizerPlane(window.Handle, a, b, c, d, Name(id), viewport));

        /// <summary>The axis vector determines the direction and height of the cone.</summary>
        public bool AddCone(float x, float y, float z, float dx, float dy, float dz, float angleDegrees,
            string id = "cone", int viewport = 0)
        {
            if (!(angleDegrees > 0 && angleDegrees < 90)) throw new ArgumentOutOfRangeException(nameof(angleDegrees));
            return Success(visualizerCone(window.Handle, x, y, z, dx, dy, dz, angleDegrees, Name(id), viewport));
        }

        public bool RemovePointCloud(string id = "cloud", int viewport = 0)
            => Success(visualizerRemove(window.Handle, Name(id), viewport, 0));
        public bool RemoveAllPointClouds(int viewport = 0) => Success(visualizerRemove(window.Handle, null, viewport, 0));
        public bool RemoveShape(string id, int viewport = 0) => Success(visualizerRemove(window.Handle, Name(id), viewport, 1));
        public bool RemoveAllShapes(int viewport = 0) => Success(visualizerRemove(window.Handle, null, viewport, 1));
    }
}
