using System;
using System.Runtime.InteropServices;
using PointCloudSharp;
using static PclCSharp.VisualizationWindow;

namespace PclCSharp
{
    /// <summary>Simple standalone viewer with PCL's own rendering thread. Dispose on the creating thread.</summary>
    public sealed class CloudViewer : IDisposable
    {
        private const string Library = CloudAlgorithmInterop.Library;
        private readonly VisualizationWindow window;

        [DllImport(Library)] private static extern IntPtr cloudViewerCreate(string title);
        [DllImport(Library)] private static extern void cloudViewerDestroy(IntPtr viewer);
        [DllImport(Library)] private static extern int cloudViewerShow(IntPtr viewer, IntPtr cloud, IntPtr rgb, string id);
        [DllImport(Library)] private static extern int cloudViewerShowRgba(IntPtr viewer, IntPtr cloud, string id);
        [DllImport(Library)] private static extern int cloudViewerStopped(IntPtr viewer, int milliseconds);

        public CloudViewer(string title = "Cloud Viewer")
        {
            window = new VisualizationWindow(title, cloudViewerCreate, cloudViewerDestroy);
        }

        public bool ShowCloud(PointCloudXYZ cloud, string id = "cloud")
        {
            int status = cloudViewerShow(window.Handle, CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud)),
                IntPtr.Zero, Name(id));
            GC.KeepAlive(cloud);
            return Success(status);
        }

        public bool ShowCloud(PointCloudXYZRGB cloud, string id = "cloud")
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            int status = cloudViewerShow(window.Handle, IntPtr.Zero, cloud.PointCloudXYZRGBPointer, Name(id));
            GC.KeepAlive(cloud);
            return Success(status);
        }

        /// <summary>Displays the RGB channels of an RGBA cloud. PCL CloudViewer renders each point as opaque.</summary>
        public bool ShowCloud(PointCloudXYZRGBA cloud, string id = "cloud")
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            int status = cloudViewerShowRgba(window.Handle, cloud.PointCloudXYZRGBAPointer, Name(id));
            GC.KeepAlive(cloud);
            return Success(status);
        }

        public bool WasStopped(int milliseconds = 1)
        {
            if (milliseconds < 0) throw new ArgumentOutOfRangeException(nameof(milliseconds));
            return Success(cloudViewerStopped(window.Handle, milliseconds));
        }

        public void Dispose() => window.Dispose();
    }
}
