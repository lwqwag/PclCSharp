using System.Globalization;
using PclCSharp;
using PointCloudSharp;

if (args.Length > 1 || (args.Length == 1 && args[0] != "--verify"))
{
    Console.Error.WriteLine("Usage: InteractiveIcpDemo [--verify]");
    return 2;
}

PointXYZ[][] frames = CreateFrames();
using var sequence = new IcpSequence(frames);
if (args.Length == 1)
{
    Verify(sequence, frames);
    return 0;
}

using var viewer = new PCLVisualizer("Interactive ICP");
viewer.SetBackgroundColor(0.06, 0.09, 0.13);
Require(viewer.AddPointCloud(sequence.Reference, "reference"));
Require(viewer.AddPointCloud(sequence.Preview, "preview"));
Require(viewer.SetPointColor(0.27, 0.79, 0.69, "reference"));
Require(viewer.SetPointColor(1, 0.63, 0.32, "preview"));
Require(viewer.SetPointSize(5, "reference"));
Require(viewer.SetPointSize(3, "preview"));
Require(viewer.AddText("F8  Step    F9  Next frame    F10  Reset    Esc  Close", 12, 10, "controls"));
Require(viewer.AddText("Green  Reference    Orange  Current frame", 12, 30, "legend"));
Require(viewer.AddText(Status("Ready"), 12, 50, "status"));
viewer.ResetCamera();
viewer.SetCameraPosition(1.9, 1.6, 2.4, 0, 0, 0, 0, 0, 1);

bool closing = false;
viewer.Keyboard += (key, pressed) =>
{
    if (!pressed || closing)
        return;

    switch (key)
    {
        case "F8":
            if (sequence.Step())
            {
                Require(viewer.UpdatePointCloud(sequence.Preview, "preview"));
                ShowStatus("Step completed");
            }
            else
                ShowStatus("No matching pose");
            break;
        case "F9":
            if (sequence.NextFrame())
                ShowPair("Ready");
            else
                ShowStatus(sequence.FrameNumber == sequence.FrameCount ? "Last frame" : "Run a step first");
            break;
        case "F10":
            sequence.Reset();
            ShowPair("Reset");
            break;
        case "Escape":
            closing = true;
            break;
    }
};
while (!closing && !viewer.WasStopped)
    viewer.SpinOnce(16);
return 0;

string Status(string action)
{
    string fitness = sequence.Iteration == 0 ? "-" : sequence.Fitness.ToString("G4", CultureInfo.InvariantCulture);
    return $"Frame {sequence.FrameNumber}/{sequence.FrameCount} | Step {sequence.Iteration} | Fitness {fitness} | {action}";
}

void ShowStatus(string action) => Require(viewer.UpdateText(Status(action), 12, 50, "status"));

void ShowPair(string action)
{
    Require(viewer.UpdatePointCloud(sequence.Reference, "reference"));
    Require(viewer.UpdatePointCloud(sequence.Preview, "preview"));
    ShowStatus(action);
}

static void Require(bool success)
{
    if (!success)
        throw new InvalidOperationException("The PCL visualizer could not update the requested object.");
}

static PointXYZ[][] CreateFrames()
{
    var points = new List<PointXYZ>();
    for (int i = -4; i <= 4; ++i)
        for (int j = -3; j <= 3; ++j)
            for (int k = -2; k <= 2; ++k)
                points.Add(new PointXYZ(
                    .18f * i + .012f * MathF.Sin(j + 2 * k),
                    .17f * j + .011f * MathF.Cos(i + k),
                    .16f * k + .014f * MathF.Sin(2 * i + j)));

    // These are independent inverse poses, so the fixture does not use the tested matrix composition.
    float cz = MathF.Cos(.12f), sz = MathF.Sin(.12f);
    float cx = MathF.Cos(-.12f), sx = MathF.Sin(-.12f);
    var first = points.ToArray();
    var second = Array.ConvertAll(first, point => new PointXYZ(
        cz * (point.X - .045f) + sz * (point.Y + .035f),
        -sz * (point.X - .045f) + cz * (point.Y + .035f),
        point.Z - .018f));
    var third = Array.ConvertAll(second, point => new PointXYZ(
        point.X + .032f,
        cx * (point.Y - .035f) + sx * (point.Z - .023f),
        -sx * (point.Y - .035f) + cx * (point.Z - .023f)));
    return [first, second, third];
}

static void Verify(IcpSequence sequence, PointXYZ[][] frames)
{
    static void Check(bool ok, string description)
    {
        if (!ok) throw new InvalidOperationException(description);
    }

    Check(!sequence.NextFrame(), "A frame without a successful step must not advance.");
    Check(Rms(sequence.Preview, frames[1]) < 1e-6, "The first preview must show the raw second frame.");
    for (int step = 0; step < 4; ++step)
        Check(sequence.Step(), "Second frame ICP step failed.");
    double secondError = Rms(sequence.Preview, frames[0]);
    Check(secondError < 1e-4, $"Repeated steps applied the pose incorrectly. Second frame RMS {secondError:G6}.");
    Check(sequence.NextFrame() && sequence.FrameNumber == 3 && sequence.Iteration == 0, "Could not advance to frame 3.");
    Check(Rms(sequence.Reference, frames[0]) < 1e-4, "The new reference must be in the first frame's coordinates.");
    for (int step = 0; step < 4; ++step)
        Check(sequence.Step(), "Third frame ICP step failed.");
    double thirdError = Rms(sequence.Preview, frames[0]);
    Check(thirdError < 1e-4, $"The third frame must be transformed to the first frame once. RMS {thirdError:G6}.");
    Check(!sequence.NextFrame(), "The final frame must not wrap to the start.");
    sequence.Reset();
    Check(sequence.FrameNumber == 2 && sequence.Iteration == 0 && Rms(sequence.Preview, frames[1]) < 1e-6,
        "Reset must clear both the relative and accumulated poses.");

    var distant = Array.ConvertAll(frames[1], point => new PointXYZ(point.X + 5, point.Y, point.Z));
    using var rejected = new IcpSequence([frames[0], distant]);
    Check(!rejected.Step() && rejected.Iteration == 0 && Rms(rejected.Preview, distant) < 1e-6,
        "A rejected one-step fit must leave the preview and pose unchanged.");
    Console.WriteLine($"Interactive ICP verified. Second-frame RMS {secondError:G5}, third-frame RMS {thirdError:G5}.");
}

static double Rms(PointCloudXYZ cloud, PointXYZ[] expected)
{
    if (cloud.Size != expected.Length)
        throw new InvalidOperationException("Alignment changed the point count.");
    double sum = 0;
    for (int i = 0; i < expected.Length; ++i)
    {
        var point = cloud[i];
        double dx = point.X - expected[i].X;
        double dy = point.Y - expected[i].Y;
        double dz = point.Z - expected[i].Z;
        sum += dx * dx + dy * dy + dz * dz;
    }
    return Math.Sqrt(sum / expected.Length);
}
