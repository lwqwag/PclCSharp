using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading.Tasks;
using PointCloudSharp;

namespace PclCSharp
{
    public enum ConsensusModel
    {
        Plane,
        Line,
        Sphere,
        NormalPlane = 3,
        Cylinder = 4,
        Circle2D = 5,
        Circle3D = 6,
        Cone = 7
    }

    public sealed class ModelFitResult
    {
        internal ModelFitResult(float[] coefficients, int[] inliers)
        {
            Coefficients = coefficients;
            Inliers = inliers;
        }

        public float[] Coefficients { get; }
        public int[] Inliers { get; }
    }

    public class SampleConsensus
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudFitConsensusModel(IntPtr input, int model, double distanceThreshold,
            int maxIterations, [Out] float[] coefficients, int coefficientCount, [Out] int[] inliers, int indexCapacity);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudFitModelFromNormals(IntPtr input, IntPtr normals, int model,
            double distanceThreshold, int maxIterations, double normalDistanceWeight,
            double minRadius, double maxRadius, int optimizeCoefficients,
            [Out] float[] coefficients, int coefficientCount, [Out] int[] inliers, int indexCapacity);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudFitConsensusModelWithLimits(IntPtr input, int model, double distanceThreshold,
            int maxIterations, double minRadius, double maxRadius, int optimizeCoefficients,
            [Out] float[] coefficients, int coefficientCount, [Out] int[] inliers, int indexCapacity);

        /// <summary>Fits a circle in XY (x,y,r) or 3D (x,y,z,r,nx,ny,nz).</summary>
        public static ModelFitResult FitCircle(PointCloudXYZ cloud, ConsensusModel model, double distanceThreshold,
            int maxIterations = 100, double minRadius = 0, double maxRadius = double.MaxValue,
            bool optimizeCoefficients = true)
        {
            if (model != ConsensusModel.Circle2D && model != ConsensusModel.Circle3D)
                throw new ArgumentOutOfRangeException(nameof(model));
            CloudAlgorithmInterop.Positive(distanceThreshold, nameof(distanceThreshold));
            if (maxIterations <= 0) throw new ArgumentOutOfRangeException(nameof(maxIterations));
            ValidateRadius(minRadius, maxRadius);
            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            var coefficients = new float[model == ConsensusModel.Circle2D ? 3 : 7];
            var inliers = new int[cloud.Size];
            int count = cloudFitConsensusModelWithLimits(input, (int)model, distanceThreshold, maxIterations,
                minRadius, maxRadius, optimizeCoefficients ? 1 : 0, coefficients, coefficients.Length, inliers, inliers.Length);
            GC.KeepAlive(cloud);
            return MakeResult(count, coefficients, inliers);
        }

        private static void ValidateRadius(double minRadius, double maxRadius)
        {
            if (!(minRadius >= 0) || double.IsInfinity(minRadius)) throw new ArgumentOutOfRangeException(nameof(minRadius));
            if (!(maxRadius > minRadius) || double.IsInfinity(maxRadius)) throw new ArgumentOutOfRangeException(nameof(maxRadius));
        }

        /// <summary>Fits a cone. Coefficients are apex XYZ, axis XYZ and the half-angle in radians.</summary>
        public static ModelFitResult FitCone(PointCloudXYZ cloud, PointCloudNormal normals, double distanceThreshold,
            int maxIterations = 100, double normalDistanceWeight = 0.1, double minOpeningAngle = 0,
            double maxOpeningAngle = Math.PI / 2, bool optimizeCoefficients = true)
        {
            if (!(minOpeningAngle >= 0 && minOpeningAngle < Math.PI / 2))
                throw new ArgumentOutOfRangeException(nameof(minOpeningAngle));
            if (!(maxOpeningAngle > minOpeningAngle && maxOpeningAngle <= Math.PI / 2))
                throw new ArgumentOutOfRangeException(nameof(maxOpeningAngle));
            return FitWithNormals(cloud, normals, ConsensusModel.Cone, distanceThreshold, maxIterations,
                normalDistanceWeight, minOpeningAngle, maxOpeningAngle, optimizeCoefficients);
        }

        /// <summary>Fits a normal plane, cylinder or cone. Use FitCone to constrain the half-angle.</summary>
        /// <remarks>Normals must correspond to the cloud in input order. Radius limits apply only to cylinders.
        /// Both arrays are empty when no model is found.</remarks>
        public static ModelFitResult FitModel(PointCloudXYZ cloud, PointCloudNormal normals,
            ConsensusModel model, double distanceThreshold, int maxIterations = 100,
            double normalDistanceWeight = 0.1, double minRadius = 0, double maxRadius = double.MaxValue,
            bool optimizeCoefficients = true)
        {
            if (model != ConsensusModel.NormalPlane && model != ConsensusModel.Cylinder && model != ConsensusModel.Cone)
                throw new ArgumentOutOfRangeException(nameof(model));
            ValidateRadius(minRadius, maxRadius);
            if (model != ConsensusModel.Cylinder && (minRadius != 0 || maxRadius != double.MaxValue))
                throw new ArgumentException("Radius limits only apply to cylinders.");
            if (model == ConsensusModel.Cone)
                return FitCone(cloud, normals, distanceThreshold, maxIterations, normalDistanceWeight,
                    optimizeCoefficients: optimizeCoefficients);
            return FitWithNormals(cloud, normals, model, distanceThreshold, maxIterations,
                normalDistanceWeight, minRadius, maxRadius, optimizeCoefficients);
        }

        private static ModelFitResult FitWithNormals(PointCloudXYZ cloud, PointCloudNormal normals,
            ConsensusModel model, double distanceThreshold, int maxIterations, double normalDistanceWeight,
            double lowerLimit, double upperLimit, bool optimizeCoefficients)
        {
            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            if (normals == null) throw new ArgumentNullException(nameof(normals));
            CloudAlgorithmInterop.Positive(distanceThreshold, nameof(distanceThreshold));
            if (maxIterations <= 0) throw new ArgumentOutOfRangeException(nameof(maxIterations));
            if (!(normalDistanceWeight >= 0 && normalDistanceWeight <= 1))
                throw new ArgumentOutOfRangeException(nameof(normalDistanceWeight));
            int size = cloud.Size;
            if (normals.Size != size)
                throw new ArgumentException("Provide one normal for each input point.", nameof(normals));

            var coefficients = new float[model == ConsensusModel.NormalPlane ? 4 : 7];
            var inliers = new int[size];
            int count = cloudFitModelFromNormals(input, normals.PointCloudNormalPointer, (int)model,
                distanceThreshold, maxIterations, normalDistanceWeight, lowerLimit, upperLimit,
                optimizeCoefficients ? 1 : 0, coefficients, coefficients.Length, inliers, size);
            GC.KeepAlive(cloud);
            GC.KeepAlive(normals);
            return MakeResult(count, coefficients, inliers);
        }

        /// <summary>Finds model coefficients and zero-based inlier indices with PCL's RANSAC.</summary>
        /// <remarks>Both arrays are empty if consensus fails. Coefficients follow PCL's convention for the model.</remarks>
        public static ModelFitResult FitModel(PointCloudXYZ cloud, ConsensusModel model, double distanceThreshold,
            int maxIterations = 100)
        {
            CloudAlgorithmInterop.Positive(distanceThreshold, nameof(distanceThreshold));
            if (maxIterations <= 0)
                throw new ArgumentOutOfRangeException(nameof(maxIterations));
            int coefficientCount;
            switch (model)
            {
                case ConsensusModel.Circle2D:
                case ConsensusModel.Circle3D:
                    return FitCircle(cloud, model, distanceThreshold, maxIterations);
                case ConsensusModel.Plane:
                case ConsensusModel.Sphere:
                    coefficientCount = 4;
                    break;
                case ConsensusModel.Line:
                    coefficientCount = 6;
                    break;
                default:
                    throw new ArgumentOutOfRangeException(nameof(model));
            }

            var input = CloudAlgorithmInterop.GetPointer(cloud, nameof(cloud));
            var coefficients = new float[coefficientCount];
            var inliers = new int[cloud.Size];
            var count = cloudFitConsensusModel(input, (int)model, distanceThreshold, maxIterations,
                coefficients, coefficients.Length, inliers, inliers.Length);
            GC.KeepAlive(cloud);
            return MakeResult(count, coefficients, inliers);
        }

        private static ModelFitResult MakeResult(int count, float[] coefficients, int[] inliers)
        {
            CloudAlgorithmInterop.CheckStatus(count, nameof(FitModel));
            if (count == 0)
                return new ModelFitResult(Array.Empty<float>(), Array.Empty<int>());

            Array.Resize(ref inliers, count);
            return new ModelFitResult(coefficients, inliers);
        }

        /// @brief 使用Ransac算法拟合点云平面
        /// @param in_pc 输入的点云对象指针，使用PointCloudSharp类的PointCloudPointer属性
        /// @param distance_thresh 距离阈值
        /// @param max_itera 最大迭代次数
        /// @param normal 返回拟合平面的一般方程系数，依次包含a、b、c、d四个值。方程形式为ax+by+cz+d=0
        /// @return 返回的是拟合的点云平面与法向量是（0,0,1)平面的夹角
        /// @note 在DD马达端面跳动测量中，distance_thresh建议取10，max_itera建议取100
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, EntryPoint = "fitPlane", ExactSpelling = true)]
        public static extern float fitPlane(IntPtr in_pc, float distance_thresh, int max_itera, float[] normal);
    }
}
