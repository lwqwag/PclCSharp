#include "pcl_csharp/cloud_api.h"
#include "cloud_algorithms.h"

#include <pcl/common/transforms.h>

#include <Eigen/Core>

PCL_CSHARP_EXPORT int __stdcall cloudTransform(
    const pcl_csharp::Cloud* input, pcl_csharp::Cloud* output, const float* matrix)
{
    if (!input || !output || !matrix)
        return pcl_csharp::invalid_argument;

    try
    {
        Eigen::Matrix4f transform;
        for (int row = 0; row < 4; ++row)
        {
            for (int column = 0; column < 4; ++column)
                transform(row, column) = matrix[row * 4 + column];
        }

        if (!transform.allFinite())
            return pcl_csharp::invalid_argument;

        pcl::PointCloud<pcl::PointXYZ> result;
        pcl::transformPointCloud(*pcl_csharp::view(input), result, transform);
        *output = std::move(result);
        return 0;
    }
    catch (...)
    {
        return pcl_csharp::algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudConcatenate(
    const pcl_csharp::Cloud* first, const pcl_csharp::Cloud* second, pcl_csharp::Cloud* output)
{
    if (!first || !second || !output)
        return pcl_csharp::invalid_argument;

    try
    {
        pcl_csharp::Cloud result;
        result.reserve(first->size() + second->size());
        result.insert(result.end(), first->begin(), first->end());
        result.insert(result.end(), second->begin(), second->end());
        result.width = static_cast<std::uint32_t>(result.size());
        result.height = result.empty() ? 0 : 1;
        result.is_dense = first->is_dense && second->is_dense;
        *output = std::move(result);
        return 0;
    }
    catch (...)
    {
        return pcl_csharp::algorithm_failed;
    }
}
