#pragma once

#include "pcl_csharp/cloud_api.h"

namespace pcl_csharp
{
    using FpfhCloud = pcl::PointCloud<pcl::FPFHSignature33>;

    int computeFpfh(const Cloud::ConstPtr& input, double normal_radius, double feature_radius,
        FpfhCloud& descriptors, const Eigen::Vector3f* viewpoint = nullptr, int thread_count = 1);
}
