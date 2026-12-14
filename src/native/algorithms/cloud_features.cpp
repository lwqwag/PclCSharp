#include "cloud_algorithms.h"

#include <pcl/features/board.h>
#include <pcl/features/fpfh.h>
#include <pcl/features/integral_image_normal.h>
#include <pcl/features/pfh.h>
#include <pcl/features/shot.h>
#include <pcl/features/normal_3d.h>
#include <pcl/kdtree/kdtree_flann.h>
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

PCL_CSHARP_EXPORT int __stdcall cloudComputeKeypointFeatures(
    const Cloud* input, const void* normals_pointer, double radius, const int* indices, int count,
    float* frames, float* descriptors)
{
    const auto* normals = static_cast<const NormalCloud*>(normals_pointer);
    if (!input || !normals || !(radius > 0) || !std::isfinite(radius) || count < 0 ||
        (!indices && input->size() != static_cast<std::size_t>(count)) ||
        normals->size() != input->size() || (count && !frames && !descriptors) || !hasFinitePoints(*input))
        return invalid_argument;
    if (!count) return 0;

    try
    {
        const auto source = view(input);
        auto selected = std::make_shared<pcl::Indices>();
        if (indices)
        {
            for (int i = 0; i < count; ++i)
                if (indices[i] < 0 || static_cast<std::size_t>(indices[i]) >= source->size()) return invalid_argument;
            selected->assign(indices, indices + count);
        }
        NormalCloud::ConstPtr normalView(normals, [](const NormalCloud*) {});
        if (!std::all_of(normals->begin(), normals->end(),
            [](const pcl::Normal& normal) { return pcl::isFinite(normal); })) return invalid_argument;

        // Restrict query rows only. Both estimators search the full cloud.
        pcl::BOARDLocalReferenceFrameEstimation<pcl::PointXYZ, pcl::Normal, pcl::ReferenceFrame> board;
        board.setInputCloud(source);
        board.setInputNormals(normalView);
        if (indices) board.setIndices(selected);
        board.setRadiusSearch(radius);
        auto axes = std::make_shared<pcl::PointCloud<pcl::ReferenceFrame>>();
        board.compute(*axes);
        if (axes->size() != static_cast<std::size_t>(count)) return algorithm_failed;
        if (frames)
            for (const auto& frame : *axes) frames = std::copy_n(frame.rf, 9, frames);
        if (!descriptors) return 0;

        pcl::SHOTEstimation<pcl::PointXYZ, pcl::Normal, pcl::SHOT352, pcl::ReferenceFrame> shot;
        shot.setInputCloud(source);
        shot.setInputNormals(normalView);
        if (indices) shot.setIndices(selected);
        shot.setInputReferenceFrames(axes);
        shot.setRadiusSearch(radius);
        shot.setLRFRadius(radius);
        pcl::PointCloud<pcl::SHOT352> result;
        shot.compute(result);
        if (result.size() != axes->size()) return algorithm_failed;
        for (const auto& descriptor : result)
            descriptors = std::copy_n(descriptor.descriptor, 352, descriptors);
        return 0;
    }
    catch (...) { return algorithm_failed; }
}

PCL_CSHARP_EXPORT int __stdcall cloudComputeBoard(
    const Cloud* input, const void* normals, double radius, float* output, int count)
{
    return cloudComputeKeypointFeatures(input, normals, radius, nullptr, count, output, nullptr);
}

PCL_CSHARP_EXPORT int __stdcall cloudComputeShot352(
    const Cloud* input, const void* normals, double radius, float* output, int count)
{
    return cloudComputeKeypointFeatures(input, normals, radius, nullptr, count, nullptr, output);
}

PCL_CSHARP_EXPORT int __stdcall cloudMatchShot352(
    const float* model, int model_count, const float* scene, int scene_count, double max_squared_distance,
    int* model_rows, int* scene_rows, float* distances)
{
    if (model_count < 0 || scene_count < 0 || !(max_squared_distance > 0) || !std::isfinite(max_squared_distance) ||
        (model_count && !model) || (scene_count && (!scene || !model_rows || !scene_rows || !distances)))
        return invalid_argument;
    if (!model_count || !scene_count) return 0;
    try
    {
        auto read = [](const float* data, int row, pcl::SHOT352& feature) {
            const auto* src = data + static_cast<std::size_t>(row) * 352;
            bool nonzero = false;
            for (int k = 0; k < 352; ++k)
            {
                if (!std::isfinite(src[k])) return false;
                nonzero |= src[k] != 0;
                feature.descriptor[k] = src[k];
            }
            return nonzero;
        };
        auto valid = std::make_shared<pcl::PointCloud<pcl::SHOT352>>();
        pcl::SHOT352 feature{};
        std::vector<int> original;
        for (int i = 0; i < model_count; ++i)
            if (read(model, i, feature))
            {
                original.push_back(i);
                valid->push_back(feature);
            }
        if (valid->empty()) return 0;
        pcl::KdTreeFLANN<pcl::SHOT352> tree;
        tree.setInputCloud(valid);
        pcl::Indices nearest(1);
        std::vector<float> squared(1);
        int count = 0;
        for (int i = 0; i < scene_count; ++i)
            if (read(scene, i, feature) && tree.nearestKSearch(feature, 1, nearest, squared) == 1 &&
                squared[0] < max_squared_distance)
            {
                model_rows[count] = original[nearest[0]];
                scene_rows[count] = i;
                distances[count++] = squared[0];
            }
        return count;
    }
    catch (...) { return algorithm_failed; }
}
