using System;
using PclCSharp;
using PointCloudSharp;

namespace WpfHelixDemo
{
    internal static class OctreeSearchCase
    {
        // 该方法用于演示 C# wrapper 的 Octree 查询调用方式。
        public static void RunBasicCase(PointCloudXYZ cloud)
        {
            if (cloud == null || cloud.Size == 0)
                return;

            var query = cloud[0];

            // 八叉树分辨率需要与点云尺度匹配。
            const double resolution = 0.02;

            int foundKnn = OctreeSearch.NearestKSearch(
                cloud.PointCloudXYZPointer,
                resolution,
                query.X, query.Y, query.Z,
                k: 10,
                out int[] knnIndices,
                out float[] knnDist2);

            int foundRadius = OctreeSearch.RadiusSearch(
                cloud.PointCloudXYZPointer,
                resolution,
                query.X, query.Y, query.Z,
                radius: 0.05,
                maxNeighbors: 128,
                out int[] radiusIndices,
                out float[] radiusDist2);

            Console.WriteLine($"Octree KNN: found={foundKnn}, firstIdx={(foundKnn > 0 ? knnIndices[0] : -1)}");
            Console.WriteLine($"Octree Radius: found={foundRadius}, firstIdx={(foundRadius > 0 ? radiusIndices[0] : -1)}");
            _ = knnDist2;
            _ = radiusDist2;
        }
    }
}
