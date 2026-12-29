using System;
using PointCloudSharp;

namespace PclCSharp
{
    internal static class CloudAlgorithmInterop
    {
        internal const string Library = "PclCSharp.Native.Algorithms.dll";

        internal static IntPtr GetPointer(PointCloudXYZ cloud, string parameterName)
        {
            if (cloud == null)
                throw new ArgumentNullException(parameterName);
            if (cloud.PointCloudXYZPointer == IntPtr.Zero)
                throw new ArgumentException("The point cloud has no native data.", parameterName);
            return cloud.PointCloudXYZPointer;
        }

        internal static IntPtr GetPointer(PointCloudPointNormal cloud, string parameterName)
        {
            if (cloud == null)
                throw new ArgumentNullException(parameterName);
            IntPtr pointer = cloud.PointCloudPointNormalPointer;
            if (pointer == IntPtr.Zero)
                throw new ArgumentException("The point cloud has no native data.", parameterName);
            return pointer;
        }

        internal static void Positive(double value, string parameterName)
        {
            if (!(value > 0) || double.IsInfinity(value))
                throw new ArgumentOutOfRangeException(parameterName, "The value must be finite and positive.");
        }

        internal static void CheckStatus(int status, string algorithm)
        {
            if (status == -1)
                throw new ArgumentException(algorithm + " received invalid point cloud data or parameters.");
            if (status < 0)
                throw new InvalidOperationException(algorithm + " failed in the native PCL library.");
        }

        internal static void Apply(PointCloudXYZ input, PointCloudXYZ output,
            Func<IntPtr, IntPtr, int> algorithm, string name)
        {
            var status = algorithm(GetPointer(input, nameof(input)), GetPointer(output, nameof(output)));
            GC.KeepAlive(input);
            GC.KeepAlive(output);
            CheckStatus(status, name);
        }
    }
}
