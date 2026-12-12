using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using PclCSharp.Wpf;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using HelixToolkit.Wpf;
using Microsoft.Win32;
using PclCSharp;
using PointCloudSharp;

/*
 * Copyright (c) 2024, PclCSharp Contributors
 * WPF demo using HelixToolkit for 3D point-cloud visualization.
 * Demonstrates operators from the PclCSharp wrapper:
 *   - IO        : load / save PCD / PLY / OBJ / TXT
 *   - Filter    : voxel / approx-voxel / uniform / passThrough / statistical / radius / sigma
 *   - Segmentation : euclidean cluster / region growing / modified region growing
 *   - SampleConsensus : RANSAC plane fitting
 *   - Util      : correctPlane / calculateRunout
 */

namespace WpfHelixDemo;

public partial class MainWindow : Window
{
    // ─── Working point clouds ────────────────────────────────────────────────
    private PointCloudXYZ _inputCloud = new();
    private PointCloudXYZ _outputCloud = new();
    private PointXYZ[] _pointBuffer = [];

    // Cached plane coefficients from the last fitPlane call (a,b,c,d)
    private float[] _planeNormal = new float[4];

    // ─── Constructor ────────────────────────────────────────────────────────
    public MainWindow()
    {
        InitializeComponent();
        Closed += (_, _) => VtkViewport.Dispose();
    }

    private void ShowComparison(object sender, RoutedEventArgs e) => DisplayComparison();

    private void DisplayComparison()
    {
        Overlay.Visibility = Visibility.Collapsed;
        SelectionCanvas.Visibility = Visibility.Collapsed;
        VtkViewport.Visibility = Visibility.Collapsed;
        Comparison.Visibility = Visibility.Visible;
    }

    private void ShowVtk(Action render, string label, bool isInput = false, bool isDepth = false)
    {
        try
        {
            VtkViewport.Visibility = Visibility.Visible;
            Comparison.Visibility = Visibility.Collapsed;
            VtkViewport.UpdateLayout();
            render();
            OutputLayer.IsChecked = false;
            OutputLayer.Visibility = isInput && _outputCloud.Size > 0 ? Visibility.Visible : Visibility.Collapsed;
            SelectionMode.Visibility = isDepth ? Visibility.Collapsed : Visibility.Visible;
            UpdateOverlay();
            SetStatus(label);
        }
        catch (Exception ex)
        {
            DisplayComparison();
            MessageBox.Show(this, ex.Message, "VTK", MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    private Point? _selectionStart;

    private void ChangeRenderMode(object sender, RoutedEventArgs e)
    {
        VtkViewport.RenderMode = OffscreenMode.IsChecked == true ? VtkRenderMode.Offscreen : VtkRenderMode.Native;
        UpdateOverlay();
    }

    private void UpdateOverlay()
    {
        SelectionMode.IsChecked = false;
        SelectionCanvas.Visibility = Visibility.Collapsed;
        Overlay.Visibility = VtkViewport.IsVisible && VtkViewport.RenderMode == VtkRenderMode.Offscreen
            ? Visibility.Visible : Visibility.Collapsed;
        SelectionInfo.Text = SelectionMode.Visibility == Visibility.Collapsed
            ? "中键平移 · 滚轮缩放" : "左键旋转 · 中键平移 · 滚轮缩放";
    }

    private void ToggleOutputLayer(object sender, RoutedEventArgs e)
    {
        bool visible = OutputLayer.IsChecked == true;
        if (VtkViewport.SetLayerVisibility(1, visible) || !visible) return;
        try
        {
            VtkViewport.SetPointCloudLayer(1, _outputCloud, Colors.Orange);
        }
        catch (InvalidOperationException ex)
        {
            OutputLayer.IsChecked = false;
            SetStatus(ex.Message);
        }
    }

    private void ToggleSelection(object sender, RoutedEventArgs e)
    {
        bool active = SelectionMode.IsChecked == true;
        SelectionCanvas.Visibility = active ? Visibility.Visible : Visibility.Collapsed;
        SelectionInfo.Text = active ? "单击选点，拖动框选" : "左键旋转 · 中键平移 · 滚轮缩放";
    }

    private void BeginSelection(object sender, MouseButtonEventArgs e)
    {
        if (SelectionCanvas.CaptureMouse())
            _selectionStart = e.GetPosition(SelectionCanvas);
    }

    private void DragSelection(object sender, MouseEventArgs e)
    {
        if (_selectionStart is not Point start) return;
        var bounds = new Rect(start, e.GetPosition(SelectionCanvas));
        Canvas.SetLeft(SelectionBox, bounds.Left);
        Canvas.SetTop(SelectionBox, bounds.Top);
        SelectionBox.Width = bounds.Width;
        SelectionBox.Height = bounds.Height;
        SelectionBox.Visibility = Visibility.Visible;
    }

    private void FinishSelection(object sender, MouseButtonEventArgs e)
    {
        if (_selectionStart is not Point start) return;
        var end = e.GetPosition(SelectionCanvas);
        SelectionCanvas.ReleaseMouseCapture();
        if ((end - start).Length < 4)
        {
            var hit = VtkViewport.PickPoint(end);
            SelectionInfo.Text = hit is VtkPoint p
                ? $"图层 {p.Layer} · 点 {p.Index}\n({p.X:G5}, {p.Y:G5}, {p.Z:G5})" : "未选中点";
        }
        else
        {
            var points = VtkViewport.SelectPoints(new Rect(start, end));
            SelectionInfo.Text = $"框选 {points.Length:N0} 个点";
        }
    }

    private void CancelSelection(object sender, MouseEventArgs e)
    {
        _selectionStart = null;
        SelectionBox.Visibility = Visibility.Collapsed;
    }

    private void ShowVtkInput(object sender, RoutedEventArgs e)
    {
        if (EnsureInputCloud())
            ShowVtk(() => VtkViewport.ShowPointCloud(_inputCloud), $"VTK 输入 · {_inputCloud.Size:N0} 点", isInput: true);
    }

    private void ShowVtkOutput(object sender, RoutedEventArgs e)
    {
        if (_outputCloud.Size == 0)
        {
            SetStatus("请先运行算法生成输出点云");
            return;
        }
        ShowVtk(() => VtkViewport.ShowPointCloud(_outputCloud), $"VTK 输出 · {_outputCloud.Size:N0} 点");
    }

    private void ShowVtkRange(object sender, RoutedEventArgs e)
    {
        if (!EnsureInputCloud()) return;
        ShowVtk(() =>
        {
            using var image = RangeImage.FromPointCloud(_inputCloud);
            VtkViewport.ShowRangeImage(image);
        }, "深度图 · 近处亮，远处暗，无效像素为黑色", isDepth: true);
    }

    private void OpenVtkFile(object sender, RoutedEventArgs e)
    {
        var dialog = new OpenFileDialog { Filter = "VTK PolyData|*.vtk;*.vtp" };
        if (dialog.ShowDialog(this) == true)
            ShowVtk(() => VtkViewport.LoadPolyData(dialog.FileName), dialog.SafeFileName);
    }

    private void ResetView(object sender, RoutedEventArgs e)
    {
        if (VtkViewport.IsVisible)
            VtkViewport.ResetCamera();
        else
        {
            InputViewport.ZoomExtents();
            OutputViewport.ZoomExtents();
        }
    }

    // ═══════════════════════════════════════════════════════════════════════════
    //  Helpers
    // ═══════════════════════════════════════════════════════════════════════════

    /// <summary>
    /// Remove all children except the first (DefaultLights) from a HelixViewport3D.
    /// Visual3DCollection does not support RemoveRange, so we iterate in reverse.
    /// </summary>
    private static void ClearViewportChildren(HelixViewport3D viewport)
    {
        for (int i = viewport.Children.Count - 1; i >= 1; i--)
            viewport.Children.RemoveAt(i);
    }

    // UI thread only. The next ReadPoints call reuses this storage.
    private ReadOnlySpan<PointXYZ> ReadPoints(PointCloudXYZ cloud)
    {
        int count = cloud.Size;
        if (_pointBuffer.Length < count) _pointBuffer = new PointXYZ[count];
        return _pointBuffer.AsSpan(0, cloud.CopyTo(_pointBuffer));
    }

    private static Point3D ToPoint3D(PointXYZ p) => new(p.X, p.Y, p.Z);

    /// <summary>
    /// Display a point cloud in a HelixViewport3D using one or more PointsVisual3D.
    /// Points are coloured by Z value (blue→cyan→green→yellow→red rainbow).
    /// </summary>
    private ReadOnlySpan<PointXYZ> ShowCloud(HelixViewport3D viewport, PointCloudXYZ cloud,
                                   int highlightMin = -1, int highlightMax = -1)
    {
        DisplayComparison();
        ClearViewportChildren(viewport);

        var points = ReadPoints(cloud);
        if (points.IsEmpty) return points;

        // Find Z range
        var minmax = new double[6];
        cloud.GetMinMaxXYZ(minmax);
        double zMin = minmax[4];
        double zRange = minmax[5] - minmax[4];
        if (zRange < 1e-9) zRange = 1.0;

        // We bucket points into 6 colour bands to achieve a rainbow effect
        // without needing per-point colour support.
        const int Bands = 6;
        var buckets = new List<Point3D>[Bands];
        for (int b = 0; b < Bands; b++) buckets[b] = [];

        foreach (var point in points)
        {
            double t = (point.Z - zMin) / zRange;      // 0..1
            int band = Math.Clamp((int)(t * Bands), 0, Bands - 1);
            buckets[band].Add(ToPoint3D(point));
        }

        // Rainbow colours per band: blue→indigo→cyan→green→yellow→red
        Color[] bandColors =
        [
            Color.FromRgb(0, 50, 255),
            Color.FromRgb(0, 160, 220),
            Color.FromRgb(0, 220, 100),
            Color.FromRgb(100, 220, 0),
            Color.FromRgb(220, 180, 0),
            Color.FromRgb(220, 50,  0),
        ];

        for (int b = 0; b < Bands; b++)
        {
            if (buckets[b].Count == 0) continue;
            var pv = new PointsVisual3D
            {
                Color = bandColors[b],
                Size = 2,
                Points = new Point3DCollection(buckets[b])
            };
            viewport.Children.Add(pv);
        }

        // Highlight min / max points if indices given
        if (highlightMin >= 0 && highlightMin < points.Length)
        {
            var pt = ToPoint3D(points[highlightMin]);
            viewport.Children.Add(new PointsVisual3D
            {
                Color = Colors.Cyan,
                Size = 8,
                Points = new Point3DCollection([pt])
            });
        }
        if (highlightMax >= 0 && highlightMax < points.Length)
        {
            var pt = ToPoint3D(points[highlightMax]);
            viewport.Children.Add(new PointsVisual3D
            {
                Color = Colors.Magenta,
                Size = 8,
                Points = new Point3DCollection([pt])
            });
        }

        viewport.ZoomExtents();
        return points;
    }

    /// <summary>
    /// Display multiple clusters with distinct colours (for segmentation results).
    /// <paramref name="clusterClouds"/> is a list of per-cluster PointCloudXYZ objects.
    /// </summary>
    private void ShowClusters(HelixViewport3D viewport,
                                      IReadOnlyList<PointCloudXYZ> clusterClouds)
    {
        DisplayComparison();
        ClearViewportChildren(viewport);

        Color[] palette =
        [
            Colors.OrangeRed, Colors.DeepSkyBlue, Colors.LimeGreen,
            Colors.Gold, Colors.Orchid, Colors.Tomato, Colors.Aquamarine,
            Colors.HotPink, Colors.Chartreuse, Colors.DodgerBlue
        ];

        for (int c = 0; c < clusterClouds.Count; c++)
        {
            var points = ReadPoints(clusterClouds[c]);
            if (points.IsEmpty) continue;
            var pts = new Point3DCollection(points.Length);
            foreach (var point in points) pts.Add(ToPoint3D(point));
            viewport.Children.Add(new PointsVisual3D
            {
                Color = palette[c % palette.Length],
                Size = 2,
                Points = pts
            });
        }

        viewport.ZoomExtents();
    }

    /// <summary>Update status bar text.</summary>
    private void SetStatus(string msg) => StatusText.Text = msg;

    /// <summary>Update the info text blocks.</summary>
    private void UpdateInfo()
    {
        InputInfoText.Text = $"输入点云：{_inputCloud.Size:N0} 个点";
        OutputInfoText.Text = $"输出点云：{_outputCloud.Size:N0} 个点";
    }

    /// <summary>
    /// Show input cloud in the input viewport and refresh info.
    /// </summary>
    private void RefreshInput()
    {
        ShowCloud(InputViewport, _inputCloud);
        UpdateInfo();
    }

    /// <summary>
    /// Show output cloud in the output viewport and refresh info.
    /// </summary>
    private void RefreshOutput()
    {
        ShowCloud(OutputViewport, _outputCloud);
        UpdateInfo();
    }

    /// <summary>
    /// Generate a synthetic point cloud (disk + random noise outliers)
    /// so the demo is usable without an external file.
    /// </summary>
    private static PointCloudXYZ GenerateSyntheticCloud(int planePoints = 6_000,
                                                          int noisePoints = 200)
    {
        var points = new PointXYZ[planePoints + noisePoints];
        var rng = new Random(42);

        // Disk in the XY plane with z ≈ 0 + small noise
        for (int i = 0; i < planePoints; i++)
        {
            double angle = rng.NextDouble() * 2 * Math.PI;
            double r = Math.Sqrt(rng.NextDouble()) * 2.0; // uniform on disk radius 2
            double x = r * Math.Cos(angle);
            double y = r * Math.Sin(angle);
            double z = (rng.NextDouble() - 0.5) * 0.05;   // thin disk
            points[i] = new PointXYZ((float)x, (float)y, (float)z);
        }

        // Random outliers scattered above/below
        for (int i = 0; i < noisePoints; i++)
        {
            double x = (rng.NextDouble() - 0.5) * 6;
            double y = (rng.NextDouble() - 0.5) * 6;
            double z = (rng.NextDouble() > 0.5 ? 1 : -1) * (0.5 + rng.NextDouble() * 1.5);
            points[planePoints + i] = new PointXYZ((float)x, (float)y, (float)z);
        }

        var cloud = new PointCloudXYZ();
        cloud.AddRange(points);
        return cloud;
    }

    /// <summary>
    /// Generate a SegDemo-like cloud: many radial lines on a circle,
    /// each line extends outward with random Z, and two angle sectors have
    /// shifted Z ranges to form separable clusters.
    /// </summary>
    private static PointCloudXYZ GenerateSegDemoStyleCloud()
    {
        const int angleStart = 0;
        const int angleEnd = 360;
        const int angleStep = 4;
        const int pointsPerRay = 100;
        const double startRadius = 4.0;
        const double radiusStep = 4.0;

        var points = new PointXYZ[((angleEnd - angleStart + angleStep - 1) / angleStep) * pointsPerRay];
        int count = 0;
        var rng = new Random(42);

        for (int theta = angleStart; theta < angleEnd; theta += angleStep)
        {
            double rad = theta * Math.PI / 180.0;
            double cos = Math.Cos(rad);
            double sin = Math.Sin(rad);
            double radius = startRadius;

            for (int i = 0; i < pointsPerRay; i++)
            {
                double x = cos * radius;
                double y = sin * radius;
                double z = rng.NextDouble() * 10.0 - 5.0; // [-5, 5]

                if (theta > 160 && theta < 210)
                    z = rng.NextDouble() * 10.0 - 30.0;   // [-30, -20]
                else if (theta > 40 && theta < 90)
                    z = rng.NextDouble() * 10.0 + 30.0;   // [30, 40]

                points[count++] = new PointXYZ((float)x, (float)y, (float)z);
                radius += radiusStep;
            }
        }

        var cloud = new PointCloudXYZ();
        cloud.AddRange(points);
        return cloud;
    }

    // ═══════════════════════════════════════════════════════════════════════════
    //  IO Tab handlers
    // ═══════════════════════════════════════════════════════════════════════════

    private void LoadPcdBtn_Click(object sender, RoutedEventArgs e)
        => LoadFile("PCD 文件|*.pcd", path =>
        {
            _inputCloud.Clear();
            int ret = Io.loadPcdFile(path, _inputCloud.PointCloudXYZPointer);
            if (ret == 0)
            {
                MessageBox.Show("加载 PCD 失败。", "错误");
                return false;
            }
            return true;
        });

    private void LoadPlyBtn_Click(object sender, RoutedEventArgs e)
        => LoadFile("PLY 文件|*.ply", path =>
        {
            _inputCloud.Clear();
            int ret = Io.loadPlyFile(path, _inputCloud.PointCloudXYZPointer);
            if (ret == 0)
            {
                MessageBox.Show("加载 PLY 失败。", "错误");
                return false;
            }
            return true;
        });

    private void LoadObjBtn_Click(object sender, RoutedEventArgs e)
        => LoadFile("OBJ 文件|*.obj", path =>
        {
            _inputCloud.Clear();
            int ret = Io.loadObjFile(path, _inputCloud.PointCloudXYZPointer);
            if (ret == 0)
            {
                MessageBox.Show("加载 OBJ 失败。", "错误");
                return false;
            }
            return true;
        });

    private void LoadTxtBtn_Click(object sender, RoutedEventArgs e)
        => LoadFile("TXT 文件|*.txt", path =>
        {
            _inputCloud.Clear();
            int ret = Io.loadTxtFile(path, _inputCloud.PointCloudXYZPointer);
            if (ret == 0)
            {
                MessageBox.Show("加载 TXT 失败。", "错误");
                return false;
            }
            return true;
        });

    private void SavePcdBtn_Click(object sender, RoutedEventArgs e)
        => SaveFile("PCD 文件|*.pcd", path =>
            Io.savePcdFile(path, _outputCloud.PointCloudXYZPointer, 0));

    private void SavePlyBtn_Click(object sender, RoutedEventArgs e)
        => SaveFile("PLY 文件|*.ply", path =>
            Io.savePlyFile(path, _outputCloud.PointCloudXYZPointer, 0));

    private void GenSyntheticBtn_Click(object sender, RoutedEventArgs e)
    {
        _inputCloud = GenerateSyntheticCloud();
        RefreshInput();
        SetStatus($"已生成合成点云 – {_inputCloud.Size:N0} 个点");
    }

    // Shared helpers for open / save dialogs
    private void LoadFile(string filter, Func<string, bool> load)
    {
        var dlg = new OpenFileDialog { Filter = filter };
        if (dlg.ShowDialog() != true) return;
        try
        {
            if (!load(dlg.FileName)) return;
            RefreshInput();
            SetStatus($"已加载：{System.IO.Path.GetFileName(dlg.FileName)} ({_inputCloud.Size:N0} pts)");
        }
        catch (Exception ex)
        {
            MessageBox.Show($"操作失败：{ex.Message}", "错误",
                            MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    private void GenSegDemoCloudBtn_Click(object sender, RoutedEventArgs e)
    {
        _inputCloud = GenerateSegDemoStyleCloud();
        RefreshInput();
        SetStatus($"已生成 SegDemo 风格点云 – {_inputCloud.Size:N0} 个点");
    }

    private void SaveFile(string filter, Action<string> save)
    {
        if (_outputCloud.Size == 0)
        {
            MessageBox.Show("输出点云为空，请先执行一个算子。", "提示");
            return;
        }
        var dlg = new SaveFileDialog { Filter = filter };
        if (dlg.ShowDialog() != true) return;
        try
        {
            save(dlg.FileName);
            SetStatus($"已保存：{System.IO.Path.GetFileName(dlg.FileName)}");
        }
        catch (Exception ex)
        {
            MessageBox.Show($"保存失败：{ex.Message}", "错误",
                            MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    // ═══════════════════════════════════════════════════════════════════════════
    //  Filter Tab handlers
    // ═══════════════════════════════════════════════════════════════════════════

    private bool EnsureInputCloud()
    {
        if (_inputCloud.Size > 0) return true;
        MessageBox.Show("请先在「IO」选项卡中加载或生成点云。", "提示");
        return false;
    }

    private void RunFilter(string name, Action filter)
    {
        if (!EnsureInputCloud()) return;
        try
        {
            _outputCloud.Clear();
            filter();
            RefreshOutput();
            SetStatus($"{name} 完成 – 输入 {_inputCloud.Size:N0} 点 → 输出 {_outputCloud.Size:N0} 点");
        }
        catch (Exception ex)
        {
            MessageBox.Show($"{name} 失败：{ex.Message}", "错误",
                            MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    private void VoxelBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!double.TryParse(VoxelLeafTxt.Text, out double leaf)) leaf = 0.08;
        RunFilter("体素下采样", () =>
            Filter.voxelDownSample(_inputCloud.PointCloudXYZPointer, leaf,
                                    _outputCloud.PointCloudXYZPointer));
    }

    private void ApproxVoxelBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!double.TryParse(ApproxVoxelLeafTxt.Text, out double leaf)) leaf = 0.08;
        RunFilter("近似体素下采样", () =>
            Filter.approximateVoxelDownSample(_inputCloud.PointCloudXYZPointer, leaf,
                                               _outputCloud.PointCloudXYZPointer));
    }

    private void UniformBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!double.TryParse(UniformRadiusTxt.Text, out double r)) r = 0.1;
        RunFilter("均匀下采样", () =>
            Filter.uniformDownSample(_inputCloud.PointCloudXYZPointer, r,
                                      _outputCloud.PointCloudXYZPointer));
    }

    private void PassBtn_Click(object sender, RoutedEventArgs e)
    {
        string axis = (PassAxisCombo.SelectedItem as System.Windows.Controls.ComboBoxItem)
                      ?.Content?.ToString() ?? "z";
        if (!float.TryParse(PassMinTxt.Text, out float mn)) mn = -0.5f;
        if (!float.TryParse(PassMaxTxt.Text, out float mx)) mx = 0.5f;
        RunFilter("直通滤波", () =>
            Filter.passThroughFilter(_inputCloud.PointCloudXYZPointer, axis,
                                      mn, mx, 0, _outputCloud.PointCloudXYZPointer));
    }

    private void StaBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!int.TryParse(StaNeighborTxt.Text, out int nb)) nb = 50;
        if (!float.TryParse(StaThreshTxt.Text, out float th)) th = 1.0f;
        RunFilter("统计滤波", () =>
            Filter.staFilter(_inputCloud.PointCloudXYZPointer, nb, th,
                              _outputCloud.PointCloudXYZPointer));
    }

    private void RadiusBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!double.TryParse(RadiusTxt.Text, out double r)) r = 0.1;
        if (!int.TryParse(RadiusMinNeighborTxt.Text, out int mn)) mn = 5;
        RunFilter("半径滤波", () =>
            Filter.radiusFilter(_inputCloud.PointCloudXYZPointer, r, mn,
                                 _outputCloud.PointCloudXYZPointer));
    }

    private void SigmaBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!int.TryParse(SigmaTxt.Text, out int sg)) sg = 3;
        RunFilter("Sigma 滤波", () =>
            Filter.sigamFilter(_inputCloud.PointCloudXYZPointer, sg,
                                _outputCloud.PointCloudXYZPointer));
    }

    // ═══════════════════════════════════════════════════════════════════════════
    //  Segmentation Tab handlers
    // ═══════════════════════════════════════════════════════════════════════════

    /// <summary>
    /// Run a segmentation algorithm that fills a PointIndices object, then visualise
    /// each cluster with a different colour.
    /// </summary>
    private void RunSegmentation(string name, Action<PointCloudXYZ, PointIndices> segment)
    {
        if (!EnsureInputCloud()) return;
        var clusters = new List<PointCloudXYZ>();
        try
        {
            using var indices = new PointIndices();
            segment(_inputCloud, indices);

            // Build per-cluster PointCloudXYZ objects
            int clusterCount = indices.Size;
            for (int i = 0; i < clusterCount; i++)
            {
                var cluster = new PointCloudXYZ();
                clusters.Add(cluster);
                Util.copyPcBaseOnIndice(_inputCloud.PointCloudXYZPointer,
                                        indices.GetPointIndice(i),
                                        cluster.PointCloudXYZPointer);
            }

            ShowClusters(OutputViewport, clusters);

            if (clusters.Count == 0)
            {
                SetStatus($"{name} 完成 – 未找到任何簇，请调整参数后重试");
                return;
            }

            // Copy the largest cluster into _outputCloud for downstream use
            int maxIdx = 0, maxSize = 0;
            for (int i = 0; i < clusters.Count; i++)
            {
                int size = clusters[i].Size;
                if (size > maxSize) { maxSize = size; maxIdx = i; }
            }

            _outputCloud.Clear();
            _outputCloud.AddRange(ReadPoints(clusters[maxIdx]));

            UpdateInfo();
            SetStatus($"{name} 完成 – 找到 {clusters.Count} 个簇，最大簇 {maxSize:N0} 点");
        }
        catch (Exception ex)
        {
            MessageBox.Show($"{name} 失败：{ex.Message}", "错误",
                            MessageBoxButton.OK, MessageBoxImage.Error);
        }
        finally
        {
            foreach (var cluster in clusters) cluster.Dispose();
        }
    }

    private void EucBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!double.TryParse(EucDistTxt.Text, out double dist)) dist = 0.3;
        if (!int.TryParse(EucMinTxt.Text, out int mn)) mn = 10;
        if (!int.TryParse(EucMaxTxt.Text, out int mx)) mx = 1_000_000;

        RunSegmentation("欧式聚类", (cloud, indices) =>
        {
            Segmentation.euclideanCluster(cloud.PointCloudXYZPointer, dist, mn, mx,
                                           indices.PointIndicesPointer);
        });
    }

    private void RgBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!int.TryParse(RgNeighborTxt.Text, out int nb)) nb = 50;
        if (!float.TryParse(RgSmoothTxt.Text, out float sm)) sm = 3.0f;
        if (!float.TryParse(RgCurveTxt.Text, out float cv)) cv = 1.0f;
        if (!int.TryParse(RgMinTxt.Text, out int minS)) minS = 50;
        if (!int.TryParse(RgMaxTxt.Text, out int maxS)) maxS = 5_000_000;

        RunSegmentation("区域生长", (cloud, indices) =>
        {
            Segmentation.oriGrowRegion(cloud.PointCloudXYZPointer, nb, sm, cv,
                                        minS, maxS, indices.PointIndicesPointer);
        });
    }

    private void ModRgBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!int.TryParse(RgNeighborTxt.Text, out int nb)) nb = 50;
        if (!float.TryParse(RgSmoothTxt.Text, out float sm)) sm = 3.0f;
        if (!float.TryParse(RgCurveTxt.Text, out float cv)) cv = 1.0f;
        if (!int.TryParse(RgMinTxt.Text, out int minS)) minS = 50;
        if (!int.TryParse(RgMaxTxt.Text, out int maxS)) maxS = 5_000_000;

        if (!EnsureInputCloud()) return;
        try
        {
            _outputCloud.Clear();
            Segmentation.modifiedGrowRegion(_inputCloud.PointCloudXYZPointer, nb, sm, cv,
                                             minS, maxS, _outputCloud.PointCloudXYZPointer);
            RefreshOutput();
            SetStatus($"修正区域生长完成 – 输出 {_outputCloud.Size:N0} 点");
        }
        catch (Exception ex)
        {
            MessageBox.Show($"修正区域生长失败：{ex.Message}", "错误",
                            MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    // ═══════════════════════════════════════════════════════════════════════════
    //  Search Tab handlers (KDTree / Octree)
    // ═══════════════════════════════════════════════════════════════════════════

    private bool TryGetQueryPoint(out int queryIndex, out double qx, out double qy, out double qz)
    {
        queryIndex = -1;
        qx = qy = qz = 0;

        if (!EnsureInputCloud()) return false;

        if (!int.TryParse(SearchQueryIndexTxt.Text, out queryIndex))
            queryIndex = 0;

        if (queryIndex < 0 || queryIndex >= _inputCloud.Size)
        {
            MessageBox.Show($"查询索引越界：{queryIndex}，有效范围 [0, {_inputCloud.Size - 1}]", "提示");
            return false;
        }

        var query = _inputCloud[queryIndex];
        qx = query.X;
        qy = query.Y;
        qz = query.Z;
        return true;
    }

    private static string BuildSearchResultSummary(
        string name,
        int queryIndex,
        int found,
        IReadOnlyList<int> indices,
        IReadOnlyList<float> dist2)
    {
        string head = $"{name} 完成 | QueryIndex={queryIndex} | 命中={found}";
        if (found <= 0) return head + "\n无结果";

        int show = Math.Min(found, 8);
        var rows = new List<string>(show);
        for (int i = 0; i < show; i++)
            rows.Add($"#{i + 1}: idx={indices[i]}, dist2={dist2[i]:G6}");

        return head + "\n" + string.Join("\n", rows);
    }

    private void ShowSearchHits(
        int queryIndex,
        IReadOnlyList<int> hitIndices,
        int hitCount)
    {
        // 先显示整云，保持和其它算子一致的观察体验
        var points = ShowCloud(OutputViewport, _inputCloud);

        if (queryIndex < 0 || queryIndex >= points.Length) return;

        // 高亮查询点（白色）
        var queryPt = ToPoint3D(points[queryIndex]);
        OutputViewport.Children.Add(new PointsVisual3D
        {
            Color = Colors.White,
            Size = 10,
            Points = new Point3DCollection([queryPt])
        });

        if (hitCount <= 0) return;

        // 高亮命中邻居点（橙红色）
        var pts = new Point3DCollection();
        int max = Math.Min(hitCount, hitIndices.Count);
        for (int i = 0; i < max; i++)
        {
            int idx = hitIndices[i];
            if (idx < 0 || idx >= points.Length) continue;
            pts.Add(ToPoint3D(points[idx]));
        }

        if (pts.Count > 0)
        {
            OutputViewport.Children.Add(new PointsVisual3D
            {
                Color = Colors.OrangeRed,
                Size = 7,
                Points = pts
            });
        }

        OutputViewport.ZoomExtents();
    }

    private void KdKnnBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!TryGetQueryPoint(out int queryIndex, out double qx, out double qy, out double qz)) return;
        if (!int.TryParse(KdKTxt.Text, out int k)) k = 10;

        try
        {
            int found = KdTreeSearch.NearestKSearch(
                _inputCloud.PointCloudXYZPointer,
                qx, qy, qz,
                k,
                out int[] indices,
                out float[] dist2);

            string summary = BuildSearchResultSummary("KDTree KNN", queryIndex, found, indices, dist2);
            SearchResultText.Text = summary;
            ShowSearchHits(queryIndex, indices, found);
            SetStatus($"KDTree KNN 完成 – 命中 {found} 个邻居");
        }
        catch (Exception ex)
        {
            MessageBox.Show($"KDTree KNN 失败：{ex.Message}", "错误",
                            MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    private void KdRadiusBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!TryGetQueryPoint(out int queryIndex, out double qx, out double qy, out double qz)) return;
        if (!double.TryParse(KdRadiusTxt.Text, out double radius)) radius = 0.05;
        if (!int.TryParse(KdMaxTxt.Text, out int maxNn)) maxNn = 128;

        try
        {
            int found = KdTreeSearch.RadiusSearch(
                _inputCloud.PointCloudXYZPointer,
                qx, qy, qz,
                radius,
                maxNn,
                out int[] indices,
                out float[] dist2);

            string summary = BuildSearchResultSummary("KDTree Radius", queryIndex, found, indices, dist2);
            SearchResultText.Text = summary;
            ShowSearchHits(queryIndex, indices, found);
            SetStatus($"KDTree Radius 完成 – 命中 {found} 个邻居");
        }
        catch (Exception ex)
        {
            MessageBox.Show($"KDTree Radius 失败：{ex.Message}", "错误",
                            MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    private void OctKnnBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!TryGetQueryPoint(out int queryIndex, out double qx, out double qy, out double qz)) return;
        if (!double.TryParse(OctResolutionTxt.Text, out double resolution)) resolution = 0.02;
        if (!int.TryParse(OctKTxt.Text, out int k)) k = 10;

        try
        {
            int found = OctreeSearch.NearestKSearch(
                _inputCloud.PointCloudXYZPointer,
                resolution,
                qx, qy, qz,
                k,
                out int[] indices,
                out float[] dist2);

            string summary = BuildSearchResultSummary("Octree KNN", queryIndex, found, indices, dist2);
            SearchResultText.Text = summary;
            ShowSearchHits(queryIndex, indices, found);
            SetStatus($"Octree KNN 完成 – 命中 {found} 个邻居");
        }
        catch (Exception ex)
        {
            MessageBox.Show($"Octree KNN 失败：{ex.Message}", "错误",
                            MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    private void OctRadiusBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!TryGetQueryPoint(out int queryIndex, out double qx, out double qy, out double qz)) return;
        if (!double.TryParse(OctResolutionTxt.Text, out double resolution)) resolution = 0.02;
        if (!double.TryParse(OctRadiusTxt.Text, out double radius)) radius = 0.05;
        if (!int.TryParse(OctMaxTxt.Text, out int maxNn)) maxNn = 128;

        try
        {
            int found = OctreeSearch.RadiusSearch(
                _inputCloud.PointCloudXYZPointer,
                resolution,
                qx, qy, qz,
                radius,
                maxNn,
                out int[] indices,
                out float[] dist2);

            string summary = BuildSearchResultSummary("Octree Radius", queryIndex, found, indices, dist2);
            SearchResultText.Text = summary;
            ShowSearchHits(queryIndex, indices, found);
            SetStatus($"Octree Radius 完成 – 命中 {found} 个邻居");
        }
        catch (Exception ex)
        {
            MessageBox.Show($"Octree Radius 失败：{ex.Message}", "错误",
                            MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    // ═══════════════════════════════════════════════════════════════════════════
    //  SampleConsensus / Util Tab handlers
    // ═══════════════════════════════════════════════════════════════════════════

    private void FitPlaneBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!EnsureInputCloud()) return;
        if (!float.TryParse(FitPlaneDistTxt.Text, out float dist)) dist = 0.02f;
        if (!int.TryParse(FitPlaneIteraTxt.Text, out int itera)) itera = 100;

        try
        {
            _planeNormal = new float[4];
            float angle = SampleConsensus.fitPlane(_inputCloud.PointCloudXYZPointer,
                                                    dist, itera, _planeNormal);
            PlaneResultText.Text =
                $"法向量: ({_planeNormal[0]:F4}, {_planeNormal[1]:F4}, " +
                $"{_planeNormal[2]:F4}, {_planeNormal[3]:F4})\n" +
                $"与 Z=0 平面夹角: {angle:F4}°";
            SetStatus($"平面拟合完成 – 夹角 {angle:F4}°");
        }
        catch (Exception ex)
        {
            MessageBox.Show($"平面拟合失败：{ex.Message}", "错误",
                            MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    private void CorrectPlaneBtn_Click(object sender, RoutedEventArgs e)
    {
        if (!EnsureInputCloud()) return;
        if (_planeNormal[0] == 0 && _planeNormal[1] == 0 &&
            _planeNormal[2] == 0 && _planeNormal[3] == 0)
        {
            MessageBox.Show("请先执行「RANSAC 拟合平面」以获取法向量。", "提示");
            return;
        }

        try
        {
            _outputCloud.Clear();
            Util.correctPlane(_inputCloud.PointCloudXYZPointer,
                               _planeNormal,
                               _outputCloud.PointCloudXYZPointer);
            RefreshOutput();
            SetStatus($"平面校正完成 – 输出 {_outputCloud.Size:N0} 点");
        }
        catch (Exception ex)
        {
            MessageBox.Show($"平面校正失败：{ex.Message}", "错误",
                            MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }

    private void RunoutBtn_Click(object sender, RoutedEventArgs e)
    {
        PointCloudXYZ target = _outputCloud.Size > 0 ? _outputCloud : _inputCloud;
        if (target.Size == 0) { EnsureInputCloud(); return; }

        try
        {
            int[] minMaxIdx = new int[2];
            double runout = Util.calculateRunout(target.PointCloudXYZPointer, minMaxIdx);
            RunoutResultText.Text = $"跳动量：{runout:F6} mm";
            SetStatus($"端面跳动量计算完成：{runout:F6} mm");

            // Highlight the min/max points in the output viewport
            ShowCloud(OutputViewport, target, minMaxIdx[0], minMaxIdx[1]);
        }
        catch (Exception ex)
        {
            MessageBox.Show($"计算跳动量失败：{ex.Message}", "错误",
                            MessageBoxButton.OK, MessageBoxImage.Error);
        }
    }
}
