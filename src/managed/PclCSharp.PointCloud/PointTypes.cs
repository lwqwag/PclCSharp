using System.Runtime.InteropServices;

namespace PointCloudSharp
{
    // Compact transfer values. Field order must match PointBuffer.cpp.
    [StructLayout(LayoutKind.Sequential)]
    public readonly struct PointXYZ
    {
        public readonly float X;
        public readonly float Y;
        public readonly float Z;

        public PointXYZ(float x, float y, float z)
        {
            X = x;
            Y = y;
            Z = z;
        }
    }

    [StructLayout(LayoutKind.Sequential)]
    public readonly struct PointXYZI
    {
        public readonly float X;
        public readonly float Y;
        public readonly float Z;
        public readonly float Intensity;

        public PointXYZI(float x, float y, float z, float intensity)
        {
            X = x;
            Y = y;
            Z = z;
            Intensity = intensity;
        }
    }

    [StructLayout(LayoutKind.Sequential)]
    public readonly struct PointXYZRGB
    {
        public readonly float X;
        public readonly float Y;
        public readonly float Z;
        public readonly byte R;
        public readonly byte G;
        public readonly byte B;

        public PointXYZRGB(float x, float y, float z, byte r, byte g, byte b)
        {
            X = x;
            Y = y;
            Z = z;
            R = r;
            G = g;
            B = b;
        }
    }

    [StructLayout(LayoutKind.Sequential)]
    public readonly struct PointXYZRGBA
    {
        public readonly float X;
        public readonly float Y;
        public readonly float Z;
        public readonly byte R;
        public readonly byte G;
        public readonly byte B;
        public readonly byte A;

        public PointXYZRGBA(float x, float y, float z, byte r, byte g, byte b, byte a)
        {
            X = x;
            Y = y;
            Z = z;
            R = r;
            G = g;
            B = b;
            A = a;
        }
    }

    [StructLayout(LayoutKind.Sequential)]
    public readonly struct PointXYZNormal
    {
        public readonly float X;
        public readonly float Y;
        public readonly float Z;
        public readonly float NormalX;
        public readonly float NormalY;
        public readonly float NormalZ;
        public readonly float Curvature;

        public PointXYZNormal(float x, float y, float z, float normalX, float normalY, float normalZ, float curvature)
        {
            X = x;
            Y = y;
            Z = z;
            NormalX = normalX;
            NormalY = normalY;
            NormalZ = normalZ;
            Curvature = curvature;
        }
    }

    [StructLayout(LayoutKind.Sequential)]
    public readonly struct Normal
    {
        public readonly float NormalX;
        public readonly float NormalY;
        public readonly float NormalZ;
        public readonly float Curvature;

        public Normal(float normalX, float normalY, float normalZ, float curvature)
        {
            NormalX = normalX;
            NormalY = normalY;
            NormalZ = normalZ;
            Curvature = curvature;
        }
    }

    [StructLayout(LayoutKind.Sequential)]
    public readonly struct PointWithRange
    {
        public readonly float X;
        public readonly float Y;
        public readonly float Z;
        public readonly float Range;

        public PointWithRange(float x, float y, float z, float range)
        {
            X = x;
            Y = y;
            Z = z;
            Range = range;
        }
    }
}
