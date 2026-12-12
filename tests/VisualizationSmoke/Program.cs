using System.Diagnostics;
using System.Runtime.InteropServices;
using PclCSharp;
using PointCloudSharp;

// Opt-in desktop test. Only interact with windows belonging to this test process.
[DllImport("user32.dll", CharSet = CharSet.Unicode)]
static extern IntPtr FindWindow(string className, string title);
[DllImport("user32.dll")]
static extern uint GetWindowThreadProcessId(IntPtr window, out uint processId);
[DllImport("user32.dll")]
static extern bool PostMessage(IntPtr window, uint message, IntPtr w, IntPtr l);

static void Require(bool condition, string description)
{
    if (!condition) throw new InvalidOperationException(description);
}

static void Expect<T>(Action action) where T : Exception
{
    try { action(); }
    catch (T) { return; }
    throw new InvalidOperationException("Expected " + typeof(T).Name);
}

static void Send(string title, uint message, int w = 0, int l = 0)
{
    var hwnd = FindWindow(null, title);
    Require(hwnd != IntPtr.Zero && GetWindowThreadProcessId(hwnd, out var pid) != 0 &&
        pid == Environment.ProcessId, "Missing window: " + title);
    Require(PostMessage(hwnd, message, w, l), "Cannot send to " + title);
}

static void WaitFor(Func<bool> done, Action pump)
{
    var clock = Stopwatch.StartNew();
    while (!done())
    {
        Require(clock.Elapsed < TimeSpan.FromSeconds(5), "Window did not process the event.");
        pump();
    }
}

using var timeout = new Timer(_ => Environment.Exit(124), null, 30000, Timeout.Infinite);
using var xyz = new PointCloudXYZ();
using var rgb = new PointCloudXYZRGB();
using var normals = new PointCloudNormal();
for (int i = 0; i < 100; i++)
{
    xyz.Push(i % 10, i / 10, 0);
    rgb.Push(i % 10, i / 10, 0, 0, 220, 120);
    normals.Push(0, 0, 1, 0);
}

string title = "PCL scene " + Environment.ProcessId;
Console.WriteLine(title);
using (var viewer = new PCLVisualizer(title))
{
    Task.Run(() => Expect<InvalidOperationException>(() => viewer.ResetCamera())).GetAwaiter().GetResult();
    Expect<ArgumentException>(() => viewer.CreateViewPort(0.5, 0, 0.5, 1));
    using (var empty = new PointCloudXYZ())
        Expect<ArgumentException>(() => viewer.AddPointCloud(empty));
    int left = viewer.CreateViewPort(0, 0, 0.5, 1);
    int right = viewer.CreateViewPort(0.5, 0, 1, 1);
    Require(left != right, "Duplicate viewports");
    viewer.SetBackgroundColor(0.15, 0.2, 0.3, left);
    viewer.AddCoordinateSystem();
    using (var temporary = rgb.ToXyz())
        Require(viewer.AddPointCloud(temporary, "xyz", left), "XYZ");
    Require(viewer.AddPointCloud(rgb, "rgb", right), "RGB");
    Require(viewer.SetPointColor(1, 0, 0, "xyz", left), "Color");
    Require(viewer.SetPointSize(4, "xyz", left), "Point size");
    Require(viewer.AddPointCloudNormals(xyz, normals, 2, 1, "normals", left), "Normals");
    Require(viewer.AddText("Frame 1", 10, 10), "Text");
    Require(viewer.AddSphere(0, 0, 0, 1), "Sphere");
    Require(viewer.AddLine(0, 0, 0, 5, 5, 5), "Line");
    Require(viewer.AddPlane(0, 0, 1, 1), "Plane");
    Require(viewer.AddCone(1, 1, 1, 0, 0, 1, 15), "Cone");
    viewer.ResetCamera();
    viewer.SetCameraPosition(4, 4, 15, 4, 4, 0, 0, 1, 0, left);
    viewer.SpinOnce(50);
    Require(viewer.UpdatePointCloud(xyz, "xyz"), "Update XYZ");
    Require(viewer.UpdatePointCloud(rgb, "rgb"), "Update RGB");
    bool key = false, mouse = false;
    viewer.Keyboard += (symbol, down) => {
        if (down && symbol == "F8") key = viewer.UpdateText("Frame 2", 10, 10);
    };
    viewer.Mouse += (type, button, x, y) => mouse |= type == ViewerMouseEvent.Move && x == 20;
    Send(title, 0x200, 0, 20 | (30 << 16)); // WM_MOUSEMOVE
    Send(title, 0x100, 0x77); // WM_KEYDOWN, F8
    Send(title, 0x101, 0x77);
    WaitFor(() => key && mouse, () => viewer.SpinOnce(10));
    Require(viewer.RemoveShape("line"), "Remove line");
    Require(viewer.RemovePointCloud("rgb", right), "Remove RGB");
    viewer.RemoveAllShapes();
    viewer.RemoveAllPointClouds();
    Send(title, 0x10); // WM_CLOSE
    viewer.Spin();
    Require(viewer.WasStopped, "Scene still active");
    viewer.Dispose();
    Expect<ObjectDisposedException>(() => viewer.ResetCamera());
}

title = "Cloud viewer " + Environment.ProcessId;
Console.WriteLine(title);
using (var viewer = new CloudViewer(title))
{
    Require(viewer.ShowCloud(xyz), "Show XYZ");
    Require(viewer.ShowCloud(rgb, "rgb"), "Show RGB");
    Send(title, 0x10);
    WaitFor(() => viewer.WasStopped(10), () => Thread.Sleep(10));
}

title = "PCL chart " + Environment.ProcessId;
Console.WriteLine(title);
using (var plotter = new PCLPlotter(title))
{
    Expect<ArgumentException>(() => plotter.AddPlotData([1], [1, 2]));
    Expect<ArgumentException>(() => plotter.AddHistogramData([double.NaN, 1]));
    Expect<ArgumentException>(() => plotter.AddFeatureHistogram([1, 2, 3], 2));
    Expect<ArgumentOutOfRangeException>(() => plotter.AddFeatureHistogram([1, 2, 3], 3, index: 1));
    plotter.SetLabels("Features", "Bin", "Count");
    plotter.AddPlotData([0, 1, 2], [1, 2, 0]);
    plotter.AddFeatureHistogram([1, 2, 3, 3, 1, 2], 3, index: 1);
    plotter.SpinOnce(50);
    Require(!plotter.WasStopped, "Chart closed on first render");
    plotter.ClearPlots();
    plotter.AddHistogramData([0, 0.1, 0.5, 0.6, 1], 3);
    plotter.SpinOnce(50);
    Require(!plotter.WasStopped, "Chart closed after clearing");
    Send(title, 0x10);
    plotter.Plot();
    Require(plotter.WasStopped, "Chart still active");
}
Console.WriteLine("Visualization smoke passed.");
