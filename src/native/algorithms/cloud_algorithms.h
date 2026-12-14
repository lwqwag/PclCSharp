#pragma once

#include "pcl_csharp/cloud_api.h"

#include <algorithm>
#include <pcl/common/point_tests.h>
#include <utility>

namespace pcl_csharp
{
    // The managed caller keeps the cloud alive until this synchronous call returns.
    inline Cloud::ConstPtr view(const Cloud* cloud)
    {
        if (static_cast<std::size_t>(cloud->width) * cloud->height != cloud->size())
        {
            // The existing PointCloudXYZ methods can change the point count directly.
            Cloud::Ptr unorganized(new Cloud(*cloud));
            unorganized->width = static_cast<decltype(unorganized->width)>(cloud->size());
            unorganized->height = 1;
            return unorganized;
        }
        return Cloud::ConstPtr(cloud, [](const Cloud*) {});
    }

    inline bool hasFinitePoints(const Cloud& cloud)
    {
        return std::all_of(cloud.begin(), cloud.end(), [](const pcl::PointXYZ& point)
        {
            return pcl::isFinite(point);
        });
    }

    template <typename PointOut, typename Algorithm>
    int writeCloud(const Cloud* input, pcl::PointCloud<PointOut>* output, Algorithm algorithm)
    {
        if (!input || !output)
            return invalid_argument;

        try
        {
            pcl::PointCloud<PointOut> result;
            algorithm(view(input), result);
            *output = std::move(result);
            return 0;
        }
        catch (...)
        {
            return algorithm_failed;
        }
    }
}
