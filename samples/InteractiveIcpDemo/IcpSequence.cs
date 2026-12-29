using PclCSharp;
using PointCloudSharp;

internal sealed class IcpSequence : IDisposable
{
    private static readonly float[] Identity = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
    private readonly PointCloudXYZ[] frames;
    private readonly PointCloudXYZ relativeOutput = new();
    private int frameIndex;
    private float[] previousToFirst;
    private float[] currentToPrevious;

    internal IcpSequence(PointXYZ[][] samples)
    {
        frames = new PointCloudXYZ[samples.Length];
        try
        {
            for (int i = 0; i < frames.Length; ++i)
            {
                frames[i] = new PointCloudXYZ();
                frames[i].AddRange(samples[i]);
            }
            Reset();
        }
        catch
        {
            Dispose();
            throw;
        }
    }

    internal PointCloudXYZ Reference { get; } = new();
    internal PointCloudXYZ Preview { get; } = new();
    internal int FrameNumber => frameIndex + 1;
    internal int FrameCount => frames.Length;
    internal int Iteration { get; private set; }
    internal double Fitness { get; private set; }

    internal bool Step()
    {
        var result = Registration.IterativeClosestPoint(frames[frameIndex], frames[frameIndex - 1],
            relativeOutput, maxCorrespondenceDistance: 0.15, maxIterations: 1,
            initialTransform: currentToPrevious);
        if (!result.Converged)
            return false;

        // ICP returns the complete raw-source-to-previous pose, including the guess.
        currentToPrevious = result.Transformation;
        Transforms.Apply(frames[frameIndex], Preview, Compose(previousToFirst, currentToPrevious));
        ++Iteration;
        Fitness = result.FitnessScore;
        return true;
    }

    internal bool NextFrame()
    {
        if (Iteration == 0 || frameIndex == frames.Length - 1)
            return false;

        previousToFirst = Compose(previousToFirst, currentToPrevious);
        ++frameIndex;
        StartPair();
        return true;
    }

    internal void Reset()
    {
        frameIndex = 1;
        previousToFirst = Identity;
        StartPair();
    }

    private void StartPair()
    {
        currentToPrevious = Identity;
        Iteration = 0;
        Fitness = double.PositiveInfinity;
        Transforms.Apply(frames[frameIndex - 1], Reference, previousToFirst);
        Transforms.Apply(frames[frameIndex], Preview, previousToFirst);
    }

    private static float[] Compose(float[] previousToFirst, float[] currentToPrevious)
    {
        var currentToFirst = new float[16];
        for (int row = 0; row < 4; ++row)
            for (int column = 0; column < 4; ++column)
                for (int k = 0; k < 4; ++k)
                    currentToFirst[row * 4 + column] += previousToFirst[row * 4 + k] * currentToPrevious[k * 4 + column];
        return currentToFirst;
    }

    public void Dispose()
    {
        foreach (var frame in frames)
            frame?.Dispose();
        relativeOutput.Dispose();
        Reference.Dispose();
        Preview.Dispose();
    }
}
