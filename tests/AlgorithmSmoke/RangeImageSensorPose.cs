using System;
using PclCSharp;
using PointCloudSharp;

internal static partial class Program
{
    private static void TestRangeImageSensorPose()
    {
        using var local = new PointCloudXYZ();
        using var world = new PointCloudXYZ();
        for (int x = -5; x <= 5; ++x)
            for (int y = -5; y <= 5; ++y)
            {
                local.Push(x * .125, y * .125, 2);
                world.Push(6, -1 + y * .125, 2 - x * .125);
            }

        // A 90 degree Y rotation maps local forward to world +X, from (4, -1, 2).
        float[] pose = { 0, 0, 1, 4, 0, 1, 0, -1, -1, 0, 0, 2, 0, 0, 0, 1 };
        using var reference = RangeImage.FromPointCloud(local, .02, 1.2, 1.2);
        using var posed = RangeImage.FromPointCloud(world, pose, .02, 1.2, 1.2);
        Require(reference.Width > 0 && reference.Height > 0 && posed.Width == reference.Width &&
            posed.Height == reference.Height, "Sensor pose must preserve the projected grid for equivalent geometry");

        var referenceRanges = reference.GetRanges();
        var posedRanges = posed.GetRanges();
        Require(referenceRanges.Length == posedRanges.Length, "Sensor pose changed the number of range samples");
        int finite = 0;
        for (int i = 0; i < referenceRanges.Length; ++i)
        {
            if (float.IsInfinity(referenceRanges[i]))
                Require(posedRanges[i] == referenceRanges[i], "Sensor pose changed an unobserved pixel");
            else
            {
                ++finite;
                Require(Math.Abs(posedRanges[i] - referenceRanges[i]) < 1e-4, "Sensor-relative distances changed");
            }
        }
        Require(finite > 20, "The posed range image has too few observed pixels");

        var center = posed.GetPoint(posed.Width / 2, posed.Height / 2);
        Require(Math.Abs(center.X - 6) < .08 && Math.Abs(center.Y + 1) < .08 && Math.Abs(center.Z - 2) < .08 &&
            Math.Abs(center.Range - 2) < .02, "The center XYZ should be in world coordinates with range 2");

        Expect<ArgumentNullException>(() => RangeImage.FromPointCloud(world, sensorPose: null));
        Expect<ArgumentException>(() => RangeImage.FromPointCloud(world, new float[15]));
        var invalid = (float[])pose.Clone();
        invalid[3] = float.NaN;
        Expect<ArgumentException>(() => RangeImage.FromPointCloud(world, invalid));
        invalid = (float[])pose.Clone();
        invalid[2] = 2;
        Expect<ArgumentException>(() => RangeImage.FromPointCloud(world, invalid));
    }
}
