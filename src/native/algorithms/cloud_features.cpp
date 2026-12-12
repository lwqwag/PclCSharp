#include "cloud_algorithms.h"

#include <pcl/features/board.h>
#include <pcl/features/fpfh.h>
#include <pcl/features/integral_image_normal.h>
#include <pcl/features/pfh.h>
#include <pcl/features/shot.h>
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

PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormalsKSearch(
    const Cloud* input, int k, NormalCloud* output)
{
    if (!input || !output || k < 3 || static_cast<std::size_t>(k) > input->size() || !hasFinitePoints(*input))
        return invalid_argument;
    try
    {
        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
        estimator.setInputCloud(view(input));
        estimator.setKSearch(k);
        NormalCloud result;
        estimator.compute(result);
        if (result.size() != input->size()) return algorithm_failed;
        *output = std::move(result);
        return 0;
    }
    catch (...) { return algorithm_failed; }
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

PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormalsIndices(
    const Cloud* input, double radius, const int* indices, int index_count,
    float* output, int output_count)
{
    if (!input || radius <= 0.0 || index_count < 0 ||
        output_count != index_count * 4 ||
        (index_count > 0 && (!indices || !output)) ||
        !hasFinitePoints(*input))
        return invalid_argument;
    if (index_count == 0)
        return 0;

    for (int i = 0; i < index_count; ++i)
    {
        if (indices[i] < 0 || static_cast<std::size_t>(indices[i]) >= input->size())
            return invalid_argument;
    }

    try
    {
        pcl::PointIndices::Ptr subset(new pcl::PointIndices);
        subset->indices.assign(indices, indices + index_count);

        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
        estimator.setInputCloud(view(input));
        estimator.setRadiusSearch(radius);
        estimator.setIndices(subset);

        NormalCloud normals;
        estimator.compute(normals);
        if (normals.size() != static_cast<std::size_t>(index_count))
            return algorithm_failed;

        for (const auto& normal : normals)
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

PCL_CSHARP_EXPORT int __stdcall cloudComputePfh(
    const Cloud* input, const void* normals_pointer, double radius, float* output, int count)
{
    const auto* normals = static_cast<const NormalCloud*>(normals_pointer);
    if (!input || !normals || radius <= 0.0 || count < 0 ||
        input->size() != static_cast<std::size_t>(count) ||
        normals->size() != input->size() ||
        (count > 0 && !output) ||
        !hasFinitePoints(*input))
        return invalid_argument;
    if (count == 0)
        return 0;

    try
    {
        const auto source = view(input);
        NormalCloud::Ptr normalCopy(new NormalCloud(*normals));
        if (!std::all_of(normalCopy->begin(), normalCopy->end(),
            [](const pcl::Normal& normal) { return pcl::isFinite(normal); }))
            return invalid_argument;

        pcl::PFHEstimation<pcl::PointXYZ, pcl::Normal, pcl::PFHSignature125> estimator;
        estimator.setInputCloud(source);
        estimator.setInputNormals(normalCopy);
        estimator.setRadiusSearch(radius);

        pcl::PointCloud<pcl::PFHSignature125> descriptors;
        estimator.compute(descriptors);
        if (descriptors.size() != source->size())
            return algorithm_failed;

        for (const auto& descriptor : descriptors)
            output = std::copy_n(descriptor.histogram, 125, output);
        return 0;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormalsIntegral(
    const Cloud* input, double max_depth_change_factor, double normal_smoothing_size,
    int depth_dependent, float* output, int count)
{
    if (!input || count < 0 || input->size() != static_cast<std::size_t>(count) ||
        (count > 0 && !output) ||
        !(max_depth_change_factor > 0.0) || !std::isfinite(max_depth_change_factor) ||
        !(normal_smoothing_size >= 2.0) || !std::isfinite(normal_smoothing_size))
        return invalid_argument;

    if (input->height <= 1 || input->width == 0 ||
        static_cast<std::size_t>(input->width) * input->height != input->size())
        return invalid_argument;

    if (count == 0)
        return 0;

    try
    {
        pcl::IntegralImageNormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
        estimator.setNormalEstimationMethod(
            pcl::IntegralImageNormalEstimation<pcl::PointXYZ, pcl::Normal>::COVARIANCE_MATRIX);
        estimator.setMaxDepthChangeFactor(static_cast<float>(max_depth_change_factor));
        estimator.setNormalSmoothingSize(static_cast<float>(normal_smoothing_size));
        estimator.setDepthDependentSmoothing(depth_dependent != 0);
        Cloud::ConstPtr source(input, [](const Cloud*) {});
        estimator.setInputCloud(source);

        NormalCloud normals;
        estimator.compute(normals);
        if (normals.size() != input->size())
            return algorithm_failed;

        for (const auto& normal : normals)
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

namespace
{
    using ReferenceFrameCloud = pcl::PointCloud<pcl::ReferenceFrame>;

    ReferenceFrameCloud::Ptr computeBoardFrames(
        const Cloud::ConstPtr& input, const NormalCloud::Ptr& normals, double radius)
    {
        pcl::BOARDLocalReferenceFrameEstimation<pcl::PointXYZ, pcl::Normal, pcl::ReferenceFrame> estimator;
        estimator.setInputCloud(input);
        estimator.setInputNormals(normals);
        estimator.setRadiusSearch(static_cast<float>(radius));

        ReferenceFrameCloud::Ptr frames(new ReferenceFrameCloud);
        estimator.compute(*frames);
        return frames;
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudComputeBoard(
    const Cloud* input, const void* normals_pointer, double radius, float* output, int count)
{
    const auto* normals = static_cast<const NormalCloud*>(normals_pointer);
    if (!input || !normals || radius <= 0.0 || !std::isfinite(radius) || count < 0 ||
        input->size() != static_cast<std::size_t>(count) ||
        normals->size() != input->size() ||
        (count > 0 && !output) ||
        !hasFinitePoints(*input))
        return invalid_argument;
    if (count == 0)
        return 0;

    try
    {
        NormalCloud::Ptr normalCopy(new NormalCloud(*normals));
        if (!std::all_of(normalCopy->begin(), normalCopy->end(),
            [](const pcl::Normal& normal) { return pcl::isFinite(normal); }))
            return invalid_argument;

        const auto frames = computeBoardFrames(view(input), normalCopy, radius);
        if (frames->size() != input->size())
            return algorithm_failed;

        for (const auto& frame : *frames)
        {
            for (int i = 0; i < 9; ++i)
                *output++ = frame.rf[i];
        }
        return 0;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudComputeShot352(
    const Cloud* input, const void* normals_pointer, double radius, float* output, int count)
{
    const auto* normals = static_cast<const NormalCloud*>(normals_pointer);
    if (!input || !normals || radius <= 0.0 || !std::isfinite(radius) || count < 0 ||
        input->size() != static_cast<std::size_t>(count) ||
        normals->size() != input->size() ||
        (count > 0 && !output) ||
        !hasFinitePoints(*input))
        return invalid_argument;
    if (count == 0)
        return 0;

    try
    {
        const auto source = view(input);
        NormalCloud::Ptr normalCopy(new NormalCloud(*normals));
        if (!std::all_of(normalCopy->begin(), normalCopy->end(),
            [](const pcl::Normal& normal) { return pcl::isFinite(normal); }))
            return invalid_argument;

        const auto frames = computeBoardFrames(source, normalCopy, radius);
        if (frames->size() != source->size())
            return algorithm_failed;

        pcl::SHOTEstimation<pcl::PointXYZ, pcl::Normal, pcl::SHOT352, pcl::ReferenceFrame> estimator;
        estimator.setInputCloud(source);
        estimator.setInputNormals(normalCopy);
        estimator.setInputReferenceFrames(frames);
        estimator.setRadiusSearch(static_cast<float>(radius));
        estimator.setLRFRadius(static_cast<float>(radius));

        pcl::PointCloud<pcl::SHOT352> descriptors;
        estimator.compute(descriptors);
        if (descriptors.size() != source->size())
            return algorithm_failed;

        for (const auto& descriptor : descriptors)
            output = std::copy_n(descriptor.descriptor, 352, output);
        return 0;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}
