using System.Windows;
using PclCSharp;
using PointCloudSharp;

namespace WpfHelixDemo;

public partial class MainWindow
{
    private void RoundModel_Click(object sender, RoutedEventArgs e)
    {
        try
        {
            var model = sender == ConeBtn ? ConsensusModel.Cone :
                sender == Circle3DBtn ? ConsensusModel.Circle3D : ConsensusModel.Circle2D;
            bool cone = model == ConsensusModel.Cone;
            using var normals = new PointCloudNormal();
            _inputCloud.Clear();
            _outputCloud.Clear();
            const double angle = Math.PI / 6;
            var random = new Random(42);
            for (int row = 0; row < (cone ? 24 : 1); row++)
            {
                double h = .25 + row * .03;
                for (int i = 0; i < 128; ++i)
                {
                    double theta = Math.Tau * i / 128;
                    double x = Math.Cos(theta), y = Math.Sin(theta);
                    double r = (cone ? h * Math.Tan(angle) : .4) + .001 * (random.NextDouble() - .5);
                    if (cone)
                    {
                        _inputCloud.Push(r * x, r * y, h);
                        normals.Push(Math.Cos(angle) * x, Math.Cos(angle) * y, -Math.Sin(angle), 0);
                    }
                    else if (model == ConsensusModel.Circle3D)
                        _inputCloud.Push(r * x, .8 * r * y, .6 * r * y);
                    else
                        _inputCloud.Push(r * x, r * y, 0);
                }
            }
            for (int i = 0; i < 40; ++i)
            {
                _inputCloud.Push(.7 + .2 * random.NextDouble(), random.NextDouble() - .5, random.NextDouble());
                if (cone) normals.Push(0, 0, 1, 0);
            }
            RefreshInput();
            RefreshOutput();
            var fit = cone
                ? SampleConsensus.FitCone(_inputCloud, normals, .005, minOpeningAngle: .4, maxOpeningAngle: .65)
                : SampleConsensus.FitCircle(_inputCloud, model, .005, minRadius: .35, maxRadius: .45);
            if (fit.Inliers.Length == 0) throw new InvalidOperationException("没有找到符合约束的模型。");
            Filter.ExtractIndices(_inputCloud, _outputCloud, fit.Inliers);
            RefreshOutput();
            UpdateInfo();
            var c = fit.Coefficients;
            string measure = cone ? $"半角 {c[6] * 180 / Math.PI:F2}°" :
                $"半径 {c[model == ConsensusModel.Circle2D ? 2 : 3]:F4} m";
            RoundResult.Text = $"{model} · {measure} · 内点 {fit.Inliers.Length}/{_inputCloud.Size}";
            SetStatus(RoundResult.Text);
        }
        catch (Exception ex)
        {
            RoundResult.Text = $"拟合失败 · {ex.Message}";
            SetStatus(RoundResult.Text);
        }
    }
}
