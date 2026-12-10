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
        Sphere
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
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, EntryPoint = "fitPlane", CharSet = CharSet.Auto)]
        public static extern float fitPlane(IntPtr in_pc, float distance_thresh, int max_itera, float[] normal);
    }
}
