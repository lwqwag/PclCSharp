#include "cloud_algorithms.h"

#include <cmath>
#include <limits>
#include <pcl/ModelCoefficients.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/project_inliers.h>
#include <pcl/filters/random_sample.h>
#include <pcl/sample_consensus/model_types.h>

using namespace pcl_csharp;

PCL_CSHARP_EXPORT int __stdcall cloudRemoveNonFinite(const Cloud* input, Cloud* output)
{
    return writeCloud(input, output, [](const Cloud::ConstPtr& source, Cloud& result)
    {
        pcl::Indices kept;
        if (source->is_dense && !hasFinitePoints(*source))
        {
            // PointCloudXYZ can be populated manually without updating is_dense.
            Cloud copy(*source);
            copy.is_dense = false;
            pcl::removeNaNFromPointCloud(copy, result, kept);
            return;
        }
        pcl::removeNaNFromPointCloud(*source, result, kept);
    });
}

PCL_CSHARP_EXPORT int __stdcall cloudCropBox(
    const Cloud* input, Cloud* output, float min_x, float min_y, float min_z,
    float max_x, float max_y, float max_z, int negative)
{
    return writeCloud(input, output, [&](const Cloud::ConstPtr& source, Cloud& result)
    {
        pcl::CropBox<pcl::PointXYZ> filter;
        filter.setInputCloud(source);
        filter.setMin(Eigen::Vector4f(min_x, min_y, min_z, 1.0f));
        filter.setMax(Eigen::Vector4f(max_x, max_y, max_z, 1.0f));
        filter.setNegative(negative != 0);
        filter.filter(result);
    });
}

PCL_CSHARP_EXPORT int __stdcall cloudRandomSample(
    const Cloud* input, Cloud* output, unsigned int count, unsigned int seed)
{
    return writeCloud(input, output, [&](const Cloud::ConstPtr& source, Cloud& result)
    {
        pcl::RandomSample<pcl::PointXYZ> filter;
        filter.setInputCloud(source);
        filter.setSample(count);
        filter.setSeed(seed);
        filter.filter(result);
    });
}

// PCL's copyPointCloud fast path ignores ordering when every point is
// selected. Gather both types identically, including full permutations.
template <typename CloudT>
static int extractRows(const CloudT* input, CloudT* output, const int* indices, int count, int negative)
{
    if (!input || !output || count < 0 || (count != 0 && !indices))
        return invalid_argument;

    for (int i = 0; i < count; ++i)
    {
        if (indices[i] < 0 || static_cast<std::size_t>(indices[i]) >= input->size())
            return invalid_argument;
    }

    try
    {
        CloudT result;
        result.header = input->header;
        result.sensor_origin_ = input->sensor_origin_;
        result.sensor_orientation_ = input->sensor_orientation_;
        result.is_dense = input->is_dense;
        bool identity = true;
        if (negative)
        {
            std::vector<bool> excluded(input->size());
            for (int i = 0; i < count; ++i) excluded[indices[i]] = true;
            for (std::size_t i = 0; i < input->size(); ++i)
                if (!excluded[i]) result.points.push_back(input->points[i]);
        }
        else
        {
            result.points.reserve(count);
            for (int i = 0; i < count; ++i)
            {
                identity = identity && indices[i] == i;
                result.points.push_back(input->points[indices[i]]);
            }
        }
        const bool organized = identity && result.size() == input->size() &&
            static_cast<std::size_t>(input->width) * input->height == input->size();
        result.width = organized ? input->width : static_cast<std::uint32_t>(result.size());
        result.height = organized ? input->height : 1;
        *output = std::move(result);
        return 0;
    }
    catch (...) { return algorithm_failed; }
}

PCL_CSHARP_EXPORT int __stdcall cloudExtractIndices(
    const Cloud* input, Cloud* output, const int* indices, int count, int negative)
{
    return extractRows(input, output, indices, count, negative);
}

PCL_CSHARP_EXPORT int __stdcall cloudExtractNormalIndices(
    const pcl::PointCloud<pcl::Normal>* input, pcl::PointCloud<pcl::Normal>* output,
    const int* indices, int count, int negative)
{
    return extractRows(input, output, indices, count, negative);
}

PCL_CSHARP_EXPORT int __stdcall cloudProjectOnPlane(
    const Cloud* input, Cloud* output, float a, float b, float c, float d)
{
    const double length = std::hypot(static_cast<double>(a), static_cast<double>(b), static_cast<double>(c));
    if (!std::isfinite(length) || length == 0.0 || !std::isfinite(d / length) ||
        std::abs(d / length) > (std::numeric_limits<float>::max)())
        return invalid_argument;

    return writeCloud(input, output, [&](const Cloud::ConstPtr& source, Cloud& result)
    {
        pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
        coefficients->values = {
            static_cast<float>(a / length), static_cast<float>(b / length),
            static_cast<float>(c / length), static_cast<float>(d / length)
        };

        pcl::ProjectInliers<pcl::PointXYZ> filter;
        filter.setInputCloud(source);
        filter.setModelType(pcl::SACMODEL_PLANE);
        filter.setModelCoefficients(coefficients);
        filter.filter(result);
    });
}
