using System;
using System.IO;
using System.Runtime.InteropServices;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Interop;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using PointCloudSharp;

namespace PclCSharp.Wpf;

public enum VtkRenderMode { Native, Offscreen }

[StructLayout(LayoutKind.Sequential)]
public readonly struct VtkPoint
{
    public readonly int Layer;
    public readonly int Index;
    public readonly double X;
    public readonly double Y;
    public readonly double Z;
}

/// <summary>Hosts a VTK renderer on the WPF dispatcher. Call Show methods after Loaded.</summary>
public sealed partial class VtkView : Decorator, IDisposable
{
    private const string Library = "PclCSharp.Native.Algorithms.dll";
    private readonly Image _image = new() { Stretch = Stretch.Fill };
    private NativeHost? _host;
    private IntPtr _view;
    private int _width = 1;
    private int _height = 1;
    private bool _disposed;
    private Window? _owner;

    public static readonly DependencyProperty RenderModeProperty = DependencyProperty.Register(
        nameof(RenderMode), typeof(VtkRenderMode), typeof(VtkView),
        new PropertyMetadata(VtkRenderMode.Native, (control, _) => ((VtkView)control).ChangeMode()),
        value => value is VtkRenderMode.Native or VtkRenderMode.Offscreen);

    public VtkRenderMode RenderMode
    {
        get => (VtkRenderMode)GetValue(RenderModeProperty);
        set => SetValue(RenderModeProperty, value);
    }

    public VtkView()
    {
        Loaded += OnLoaded;
        SizeChanged += (_, _) => Resize();
        Focusable = true;
        ClipToBounds = true;
    }

    private void OnLoaded(object sender, RoutedEventArgs args)
    {
        if (_disposed) return;
        if (_owner != null) _owner.Closed -= OwnerClosed;
        _owner = Window.GetWindow(this);
        if (_owner != null) _owner.Closed += OwnerClosed;
        if (Child == null || (_host != null) != (RenderMode == VtkRenderMode.Native))
            ChangeMode();
        Resize();
    }

    private void OwnerClosed(object? sender, EventArgs args) => Dispose();

    private void ChangeMode()
    {
        if (!IsLoaded || _disposed) return;
        EndDrag();
        var oldHost = _host;
        var oldView = _view;
        var nextHost = RenderMode == VtkRenderMode.Native ? new NativeHost() : null;
        // Create the replacement before releasing the current OpenGL context.
        if (nextHost != null) Child = nextHost;
        _host = nextHost;
        _view = IntPtr.Zero;
        try
        {
            if (oldView != IntPtr.Zero)
                vtkViewCopyScene(GetView(), oldView);
        }
        catch
        {
            if (_view != IntPtr.Zero) vtkViewDestroy(_view);
            nextHost?.Dispose();
            _host = oldHost;
            _view = oldView;
            Child = oldHost is null ? _image : oldHost;
            throw;
        }
        if (oldView != IntPtr.Zero) vtkViewDestroy(oldView);
        oldHost?.Dispose();
        if (nextHost == null) Child = _image;
        else _image.Source = null;
        Present();
    }

    private void Resize()
    {
        if (_disposed || ActualWidth <= 0 || ActualHeight <= 0) return;
        var dpi = VisualTreeHelper.GetDpi(this);
        int width = Math.Max(1, (int)Math.Round(ActualWidth * dpi.DpiScaleX));
        int height = Math.Max(1, (int)Math.Round(ActualHeight * dpi.DpiScaleY));
        if (width == _width && height == _height) return;
        _width = width;
        _height = height;
        if (_view == IntPtr.Zero) return;
        vtkViewResize(_view, width, height);
        Present();
    }

    protected override void OnDpiChanged(DpiScale oldDpi, DpiScale newDpi)
    {
        base.OnDpiChanged(oldDpi, newDpi);
        Resize();
    }

    private void Present()
    {
        if (_view == IntPtr.Zero || _host != null) return;
        var bitmap = _image.Source as WriteableBitmap;
        if (bitmap == null || bitmap.PixelWidth != _width || bitmap.PixelHeight != _height)
        {
            var dpi = VisualTreeHelper.GetDpi(this);
            bitmap = new WriteableBitmap(_width, _height, dpi.PixelsPerInchX, dpi.PixelsPerInchY,
                PixelFormats.Bgr32, null);
            _image.Source = bitmap;
        }
        bitmap.Lock();
        try
        {
            if (vtkViewReadFrame(_view, bitmap.BackBuffer, _width, _height, bitmap.BackBufferStride) != 0)
                throw new InvalidOperationException("Could not read the VTK frame.");
            bitmap.AddDirtyRect(new Int32Rect(0, 0, _width, _height));
        }
        finally { bitmap.Unlock(); }
    }

    private IntPtr GetView()
    {
        VerifyAccess();
        ObjectDisposedException.ThrowIf(_disposed, this);
        if (Child == null && IsLoaded) ChangeMode();
        if (!IsLoaded || (_host != null && _host.Handle == IntPtr.Zero))
            throw new InvalidOperationException("Load the VTK view before rendering.");
        if (_view != IntPtr.Zero) return _view;
        Resize();
        try
        {
            _view = vtkViewCreate(_host?.Handle ?? IntPtr.Zero, _width, _height);
        }
        catch (EntryPointNotFoundException ex)
        {
            throw new NotSupportedException("Build PclCSharp with VTK visualization enabled.", ex);
        }
        if (_view == IntPtr.Zero)
            throw new InvalidOperationException("Could not initialize the VTK render window.");
        return _view;
    }

    public void Dispose()
    {
        VerifyAccess();
        if (_disposed) return;
        EndDrag();
        _disposed = true;
        if (_owner != null) _owner.Closed -= OwnerClosed;
        if (_view != IntPtr.Zero) vtkViewDestroy(_view);
        _view = IntPtr.Zero;
        _host?.Dispose();
        _image.Source = null;
        Child = null;
    }

    private sealed class NativeHost : HwndHost
    {
        protected override HandleRef BuildWindowCore(HandleRef hwndParent)
        {
            const int child = 0x40000000, visible = 0x10000000, clipChildren = 0x02000000;
            var host = CreateWindowExW(0, "STATIC", null, child | visible | clipChildren,
                0, 0, 1, 1, hwndParent.Handle, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero);
            if (host == IntPtr.Zero)
                throw new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error());
            return new HandleRef(this, host);
        }

        protected override void DestroyWindowCore(HandleRef hwnd) => DestroyWindow(hwnd.Handle);
    }

    /// <summary>Displays a snapshot of the finite XYZ points.</summary>
    public void ShowPointCloud(PointCloudXYZ cloud)
    {
        ArgumentNullException.ThrowIfNull(cloud);
        var status = vtkViewCloud(GetView(), cloud.PointCloudXYZPointer);
        GC.KeepAlive(cloud);
        if (status != 0)
            throw new InvalidOperationException("Could not display the cloud. Check for finite XYZ points.");
        Present();
    }

    /// <summary>Displays a grayscale snapshot with invalid pixels in black.</summary>
    public void ShowRangeImage(RangeImage image)
    {
        ArgumentNullException.ThrowIfNull(image);
        var view = GetView();
        var ranges = image.GetRanges();
        if (ranges.Length == 0 || vtkViewRange(view, ranges, image.Width, image.Height) != 0)
            throw new InvalidOperationException("Could not display the image. Check for finite ranges.");
        Present();
    }

    /// <summary>Reads legacy .vtk POLYDATA or XML .vtp geometry.</summary>
    public void LoadPolyData(string path)
    {
        var fullPath = Path.GetFullPath(path);
        var xml = Path.GetExtension(path).ToLowerInvariant() switch
        {
            ".vtk" => 0,
            ".vtp" => 1,
            _ => throw new ArgumentException("Expected a .vtk or .vtp file.", nameof(path))
        };
        if (!File.Exists(fullPath))
            throw new FileNotFoundException("VTK file not found.", fullPath);
        if (vtkViewLoad(GetView(), fullPath, xml) != 0)
            throw new InvalidDataException("Could not read non-empty VTK PolyData from " + fullPath);
        Present();
    }

    public void ResetCamera()
    {
        VerifyAccess();
        if (_view != IntPtr.Zero)
            vtkViewReset(_view);
        Present();
    }

    public void Clear()
    {
        VerifyAccess();
        if (_view != IntPtr.Zero)
            vtkViewClear(_view);
        Present();
    }

    [DllImport(Library, ExactSpelling = true)]
    private static extern int vtkViewReadFrame(IntPtr view, IntPtr output, int width, int height, int stride);
    [DllImport(Library, ExactSpelling = true)]
    private static extern void vtkViewCopyScene(IntPtr target, IntPtr source);

    [DllImport("user32.dll", ExactSpelling = true, CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern IntPtr CreateWindowExW(int exStyle, string className, string? title, int style,
        int x, int y, int width, int height, IntPtr parent, IntPtr menu, IntPtr instance, IntPtr param);

    [DllImport("user32.dll")]
    private static extern bool DestroyWindow(IntPtr hwnd);

    [DllImport(Library, ExactSpelling = true)]
    private static extern IntPtr vtkViewCreate(IntPtr parent, int width, int height);
    [DllImport(Library, ExactSpelling = true)]
    private static extern void vtkViewDestroy(IntPtr view);
    [DllImport(Library, ExactSpelling = true)]
    private static extern void vtkViewResize(IntPtr view, int width, int height);
    [DllImport(Library, ExactSpelling = true)]
    private static extern void vtkViewReset(IntPtr view);
    [DllImport(Library, ExactSpelling = true)]
    private static extern void vtkViewClear(IntPtr view);
    [DllImport(Library, ExactSpelling = true)]
    private static extern int vtkViewCloud(IntPtr view, IntPtr cloud);
    [DllImport(Library, ExactSpelling = true)]
    private static extern int vtkViewRange(IntPtr view, float[] ranges, int width, int height);
    [DllImport(Library, ExactSpelling = true)]
    private static extern int vtkViewLoad(IntPtr view, [MarshalAs(UnmanagedType.LPUTF8Str)] string path, int xml);
}
