using System.Windows;
using PclCSharp;
using PointCloudSharp;

namespace WpfHelixDemo;

public partial class MainWindow
{
    private static PointXYZ[] CylinderSample()
    {
        var rng = new Random(42);
        float Noise() => (float)(rng.NextDouble() - 0.5) * 0.001f;
        var points = new List<PointXYZ>();
        for (int x = -30; x <= 30; x++)
            for (int y = -30; y <= 30; y++)
                points.Add(new PointXYZ(x * 0.025f, y * 0.025f, 0.1f + Noise()));

        for (int row = 0; row < 36; row++)
            for (int i = 0; i < 64; i++)
            {
                float angle = i * MathF.Tau / 64;
                float radius = 0.2f + Noise();
                points.Add(new PointXYZ(0.1f + radius * MathF.Cos(angle),
                    radius * MathF.Sin(angle), 0.2f + row * 0.02f));
            }

        // High outliers are removed by the Z pass-through before estimation.
        for (int i = 0; i < 50; i++)
            points.Add(new PointXYZ(rng.NextSingle() - 0.5f, rng.NextSingle() - 0.5f, 1.2f + rng.NextSingle() * 0.2f));
        return points.ToArray();
    }

    private void CylinderBtn_Click(object sender, RoutedEventArgs e)
    {
        try
        {
            _inputCloud.Clear();
            _inputCloud.AddRange(CylinderSample());
            _outputCloud.Clear();
            RefreshInput();
            RefreshOutput();

            using var filtered = new PointCloudXYZ();
            Filter.passThroughFilter(_inputCloud.PointCloudXYZPointer, "z", 0, 1, 0, filtered.PointCloudXYZPointer);
            using var normals = Features.EstimateNormalCloudKSearch(filtered, 16);
            var plane = SampleConsensus.FitModel(filtered, normals, ConsensusModel.NormalPlane,
                distanceThreshold: 0.01, maxIterations: 200, normalDistanceWeight: 0.05);
            if (plane.Inliers.Length == 0) throw new InvalidOperationException("未找到平面。");

            using var planePoints = new PointCloudXYZ();
            using var rest = new PointCloudXYZ();
            using var restNormals = new PointCloudNormal();
            Filter.ExtractIndices(filtered, planePoints, plane.Inliers);
            Filter.ExtractIndices(filtered, rest, plane.Inliers, negative: true);
            Filter.ExtractIndices(normals, restNormals, plane.Inliers, negative: true);

            var cylinder = SampleConsensus.FitModel(rest, restNormals, ConsensusModel.Cylinder,
                distanceThreshold: 0.012, maxIterations: 500, normalDistanceWeight: 0.04,
                minRadius: 0.15, maxRadius: 0.25);
            if (cylinder.Inliers.Length == 0) throw new InvalidOperationException("未找到圆柱。");

            Filter.ExtractIndices(rest, _outputCloud, cylinder.Inliers);
            ShowClusters(OutputViewport, [planePoints, _outputCloud]);
            UpdateInfo();
            CylinderResult.Text = $"半径 {cylinder.Coefficients[6]:F4} m · 平面 {plane.Inliers.Length:N0} 点 · 圆柱 {_outputCloud.Size:N0} 点";
            SetStatus($"圆柱分割完成 · {CylinderResult.Text}");
        }
        catch (Exception ex)
        {
            CylinderResult.Text = $"圆柱分割失败 · {ex.Message}";
            SetStatus(CylinderResult.Text);
        }
    }
}
