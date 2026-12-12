using System;
using System.Runtime.InteropServices;
using System.Windows;
using System.Windows.Input;
using System.Windows.Media;
using PointCloudSharp;

namespace PclCSharp.Wpf;

public sealed partial class VtkView
{
    private enum MouseAction { Move, LeftDown, LeftUp, MiddleDown, MiddleUp, RightDown, RightUp, Forward, Backward }
    private MouseButton? _dragButton;
    private Point _position;

    protected override void OnMouseDown(MouseButtonEventArgs e)
    {
        base.OnMouseDown(e);
        if (_host != null || _view == IntPtr.Zero || _dragButton != null || e.Handled) return;
        if (e.ChangedButton is not (MouseButton.Left or MouseButton.Middle or MouseButton.Right)) return;
        Focus();
        if (!CaptureMouse()) return;
        _dragButton = e.ChangedButton;
        SendMouse(e.ChangedButton switch
        {
            MouseButton.Left => MouseAction.LeftDown,
            MouseButton.Middle => MouseAction.MiddleDown,
            _ => MouseAction.RightDown
        }, e.GetPosition(this));
        e.Handled = true;
    }

    protected override void OnMouseMove(MouseEventArgs e)
    {
        base.OnMouseMove(e);
        if (_dragButton == null) return;
        SendMouse(MouseAction.Move, e.GetPosition(this));
        e.Handled = true;
    }

    protected override void OnMouseUp(MouseButtonEventArgs e)
    {
        base.OnMouseUp(e);
        if (_dragButton != e.ChangedButton) return;
        _position = e.GetPosition(this);
        EndDrag();
        e.Handled = true;
    }

    protected override void OnLostMouseCapture(MouseEventArgs e)
    {
        base.OnLostMouseCapture(e);
        EndDrag();
    }

    private void EndDrag()
    {
        var button = _dragButton;
        if (button == null) return;
        _dragButton = null;
        SendMouse(button switch
        {
            MouseButton.Left => MouseAction.LeftUp,
            MouseButton.Middle => MouseAction.MiddleUp,
            _ => MouseAction.RightUp
        }, _position);
        if (IsMouseCaptured) ReleaseMouseCapture();
    }

    protected override void OnMouseWheel(MouseWheelEventArgs e)
    {
        base.OnMouseWheel(e);
        if (_host != null || _view == IntPtr.Zero || e.Handled) return;
        SendMouse(e.Delta > 0 ? MouseAction.Forward : MouseAction.Backward, e.GetPosition(this));
        e.Handled = true;
    }

    private void SendMouse(MouseAction action, Point position)
    {
        _position = position;
        var dpi = VisualTreeHelper.GetDpi(this);
        vtkViewMouse(_view, action, (int)(position.X * dpi.DpiScaleX), (int)(position.Y * dpi.DpiScaleY),
            Keyboard.Modifiers.HasFlag(ModifierKeys.Control) ? 1 : 0,
            Keyboard.Modifiers.HasFlag(ModifierKeys.Shift) ? 1 : 0);
        Present();
    }

    /// <summary>Creates or replaces a colored layer. Layer zero is reserved for the main geometry.</summary>
    public void SetPointCloudLayer(int id, PointCloudXYZ cloud, Color color)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(id);
        ArgumentNullException.ThrowIfNull(cloud);
        int rgb = (color.R << 16) | (color.G << 8) | color.B;
        var status = vtkViewCloudLayer(GetView(), cloud.PointCloudXYZPointer, id, rgb);
        GC.KeepAlive(cloud);
        if (status != 0) throw new InvalidOperationException("Could not display the point cloud layer.");
        Present();
    }

    public bool SetLayerVisibility(int id, bool visible) => UpdateLayer(id, visible ? 1 : 0);
    public bool RemoveLayer(int id) => UpdateLayer(id, -1);

    private bool UpdateLayer(int id, int visibility)
    {
        VerifyAccess();
        if (_view == IntPtr.Zero || vtkViewLayerVisibility(_view, id, visibility) == 0) return false;
        Present();
        return true;
    }

    /// <summary>Returns the nearest projected point in a radius measured in WPF units.</summary>
    public VtkPoint? PickPoint(Point position, double radius = 6)
    {
        if (!double.IsFinite(radius) || radius <= 0) throw new ArgumentOutOfRangeException(nameof(radius));
        var hits = Select(new Rect(position.X - radius, position.Y - radius, 2 * radius, 2 * radius), true);
        return hits.Length == 0 ? null : hits[0];
    }

    /// <summary>Returns all projected points in the rectangle, including points behind other geometry.</summary>
    public VtkPoint[] SelectPoints(Rect rectangle) => Select(rectangle, false);

    private VtkPoint[] Select(Rect bounds, bool nearest)
    {
        VerifyAccess();
        if (_view == IntPtr.Zero || bounds.IsEmpty) return [];
        var dpi = VisualTreeHelper.GetDpi(this);
        int Query(VtkPoint[] buffer) => vtkViewSelect(_view, bounds.Left * dpi.DpiScaleX,
            bounds.Top * dpi.DpiScaleY, bounds.Right * dpi.DpiScaleX, bounds.Bottom * dpi.DpiScaleY,
            nearest ? 1 : 0, buffer, buffer.Length);
        var hits = new VtkPoint[nearest ? 1 : 128];
        int count = Query(hits);
        if (count == 0) return [];
        if (count > hits.Length)
        {
            hits = new VtkPoint[count];
            Query(hits);
        }
        else if (count < hits.Length)
            Array.Resize(ref hits, count);
        return hits;
    }

    [DllImport(Library, ExactSpelling = true)]
    private static extern void vtkViewMouse(IntPtr view, MouseAction action, int x, int y, int ctrl, int shift);
    [DllImport(Library, ExactSpelling = true)]
    private static extern int vtkViewCloudLayer(IntPtr view, IntPtr cloud, int id, int color);
    [DllImport(Library, ExactSpelling = true)]
    private static extern int vtkViewLayerVisibility(IntPtr view, int id, int visibility);
    [DllImport(Library, ExactSpelling = true)]
    private static extern int vtkViewSelect(IntPtr view, double left, double top, double right, double bottom,
        int nearest, [Out] VtkPoint[] buffer, int capacity);
}
