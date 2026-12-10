#include "cloud_algorithms.h"

#include <pcl/features/fpfh.h>
#include <pcl/features/normal_3d.h>
#include <pcl/keypoints/iss_3d.h>
#include <pcl/search/kdtree.h>

using namespace pcl_csharp;

namespace
{
    using NormalCloud = pcl::PointCloud<pcl::Normal>;

    NormalCloud::Ptr computeNormals(const Cloud::ConstPtr& input, double radius)
    {
        NormalCloud::Ptr normals(new NormalCloud);
        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
        estimator.setInputCloud(input);
        estimator.setRadiusSearch(radius);
        estimator.compute(*normals);
        return normals;
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormals(
    const Cloud* input, double radius, float* output, int count)
{
    if (!input || count < 0 || input->size() != static_cast<std::size_t>(count) ||
        (count != 0 && !output) || !hasFinitePoints(*input))
        return invalid_argument;
    if (count == 0)
        return 0;

    try
    {
        const auto normals = computeNormals(view(input), radius);
        if (normals->size() != input->size())
            return algorithm_failed;

        for (const auto& normal : *normals)
        {
            *output++ = normal.normal_x;
            *output++ = normal.normal_y;
            *output++ = normal.normal_z;
            *output++ = normal.curvature;
        }
        return 0;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudEstimateFpfh(
    const Cloud* input, double normal_radius, double feature_radius, float* output, int count)
{
    if (!input || count < 0 || input->size() != static_cast<std::size_t>(count) ||
        (count != 0 && !output) || !hasFinitePoints(*input))
        return invalid_argument;
    if (count == 0)
        return 0;

    try
    {
        const auto source = view(input);
        const auto normals = computeNormals(source, normal_radius);
        if (normals->size() != source->size() || !std::all_of(normals->begin(), normals->end(),
            [](const pcl::Normal& normal) { return pcl::isFinite(normal); }))
            return invalid_argument;

        pcl::FPFHEstimation<pcl::PointXYZ, pcl::Normal, pcl::FPFHSignature33> estimator;
        estimator.setInputCloud(source);
        estimator.setInputNormals(normals);
        estimator.setRadiusSearch(feature_radius);

        pcl::PointCloud<pcl::FPFHSignature33> descriptors;
        estimator.compute(descriptors);
        if (descriptors.size() != source->size())
            return algorithm_failed;

        for (const auto& descriptor : descriptors)
            output = std::copy_n(descriptor.histogram, 33, output);
        return 0;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudDetectIssKeypoints(
    const Cloud* input, Cloud* output, double salient_radius, double non_max_radius,
    double threshold21, double threshold32, int min_neighbors)
{
    if (!input || !hasFinitePoints(*input))
        return invalid_argument;

    return writeCloud(input, output, [&](const Cloud::ConstPtr& source, Cloud& result)
    {
        if (source->empty())
        {
            result = *source;
            return;
        }

        pcl::ISSKeypoint3D<pcl::PointXYZ, pcl::PointXYZ> detector;
        detector.setInputCloud(source);
        detector.setSalientRadius(salient_radius);
        detector.setNonMaxRadius(non_max_radius);
        detector.setThreshold21(threshold21);
        detector.setThreshold32(threshold32);
        detector.setMinNeighbors(min_neighbors);
        detector.compute(result);
    });
}
