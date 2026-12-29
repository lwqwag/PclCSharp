#include "cloud_algorithms.h"
#include "cloud_features.h"

#include <pcl/features/board.h>
#include <pcl/features/fpfh.h>
#include <pcl/features/integral_image_normal.h>
#include <pcl/features/pfh.h>
#include <pcl/features/shot.h>
#include <pcl/features/normal_3d.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/keypoints/iss_3d.h>
#include <pcl/search/kdtree.h>

#ifdef PCLCSHARP_HAS_OPENMP_FEATURES
#include <omp.h>
#include <set>
#include "fpfh_omp_local.hpp"
#include "normal_3d_omp_local.hpp"
#include "shot_omp_local.hpp"
#endif

using namespace pcl_csharp;

namespace
{
    using NormalCloud = pcl::PointCloud<pcl::Normal>;
    using NormalEstimator = pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal>;
    using FpfhEstimator = pcl::FPFHEstimation<pcl::PointXYZ, pcl::Normal, pcl::FPFHSignature33>;
    using ShotEstimator = pcl::SHOTEstimation<pcl::PointXYZ, pcl::Normal, pcl::SHOT352, pcl::ReferenceFrame>;
#ifdef PCLCSHARP_HAS_OPENMP_FEATURES
    using NormalEstimatorOmp = pcl::NormalEstimationOMP<pcl::PointXYZ, pcl::Normal>;
    using FpfhEstimatorOmp = pcl::FPFHEstimationOMP<pcl::PointXYZ, pcl::Normal, pcl::FPFHSignature33>;
    using ShotEstimatorOmp = pcl::SHOTEstimationOMP<pcl::PointXYZ, pcl::Normal, pcl::SHOT352, pcl::ReferenceFrame>;
#else
    using NormalEstimatorOmp = NormalEstimator;
    using FpfhEstimatorOmp = FpfhEstimator;
    using ShotEstimatorOmp = ShotEstimator;
#endif

    template <typename Serial, typename Parallel, typename Compute>
    void computeFeature(int thread_count, std::size_t rows, Compute compute)
    {
#ifdef PCLCSHARP_HAS_OPENMP_FEATURES
        if (thread_count > 1 && rows > 1)
        {
            const auto workers = (std::min)({static_cast<std::size_t>(thread_count), rows,
                static_cast<std::size_t>(omp_get_num_procs())});
            if (workers > 1)
            {
                Parallel estimator(static_cast<unsigned int>(workers));
                compute(estimator);
                return;
            }
        }
#endif
        Serial estimator;
        compute(estimator);
    }

    NormalCloud::Ptr computeNormals(const Cloud::ConstPtr& input, int thread_count, double radius,
        int k = 0, const pcl::IndicesPtr& indices = {}, const Eigen::Vector3f* viewpoint = nullptr)
    {
        NormalCloud::Ptr normals(new NormalCloud);
        computeFeature<NormalEstimator, NormalEstimatorOmp>(thread_count, indices ? indices->size() : input->size(),
            [&](NormalEstimator& estimator)
            {
                estimator.setInputCloud(input);
                if (viewpoint)
                    estimator.setViewPoint(viewpoint->x(), viewpoint->y(), viewpoint->z());
                if (indices)
                    estimator.setIndices(indices);
                if (k > 0)
                    estimator.setKSearch(k);
                else
                    estimator.setRadiusSearch(radius);
                estimator.compute(*normals);
            });
        return normals;
    }
}

int pcl_csharp::computeFpfh(const Cloud::ConstPtr& input, double normal_radius, double feature_radius,
    FpfhCloud& descriptors, const Eigen::Vector3f* viewpoint, int thread_count)
{
    const auto normals = computeNormals(input, thread_count, normal_radius, 0, {}, viewpoint);
    if (normals->size() != input->size() || !std::all_of(normals->begin(), normals->end(),
        [](const pcl::Normal& normal) { return pcl::isFinite(normal); }))
        return invalid_argument;

    computeFeature<FpfhEstimator, FpfhEstimatorOmp>(thread_count, input->size(), [&](FpfhEstimator& estimator)
    {
        estimator.setInputCloud(input);
        estimator.setInputNormals(normals);
        estimator.setRadiusSearch(feature_radius);
        estimator.compute(descriptors);
    });
    return descriptors.size() == input->size() ? 0 : algorithm_failed;
}

PCL_CSHARP_EXPORT int __stdcall cloudFeaturesOpenMpAvailable()
{
#ifdef PCLCSHARP_HAS_OPENMP_FEATURES
    return 1;
#else
    return 0;
#endif
}

PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormals(
    const Cloud* input, double radius, float* output, int count)
{
    return cloudEstimateNormalsWithThreads(input, radius, output, count, 1);
}

PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormalsWithThreads(
    const Cloud* input, double radius, float* output, int count, int thread_count)
{
    if (!input || thread_count < 1 || count < 0 || input->size() != static_cast<std::size_t>(count) ||
        (count != 0 && !output) || !hasFinitePoints(*input))
        return invalid_argument;
    if (count == 0)
        return 0;

    try
    {
        const auto normals = computeNormals(view(input), thread_count, radius);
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
    return cloudEstimateNormalsKSearchWithThreads(input, k, output, 1);
}

PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormalsKSearchWithThreads(
    const Cloud* input, int k, NormalCloud* output, int thread_count)
{
    if (!input || !output || thread_count < 1 || k < 3 || static_cast<std::size_t>(k) > input->size() ||
        !hasFinitePoints(*input))
        return invalid_argument;
    try
    {
        const auto result = computeNormals(view(input), thread_count, 0, k);
        if (result->size() != input->size()) return algorithm_failed;
        *output = std::move(*result);
        return 0;
    }
    catch (...) { return algorithm_failed; }
}

PCL_CSHARP_EXPORT int __stdcall cloudEstimateFpfh(
    const Cloud* input, double normal_radius, double feature_radius, float* output, int count)
{
    return cloudEstimateFpfhWithThreads(input, normal_radius, feature_radius, output, count, 1);
}

PCL_CSHARP_EXPORT int __stdcall cloudEstimateFpfhWithThreads(
    const Cloud* input, double normal_radius, double feature_radius, float* output, int count, int thread_count)
{
    if (!input || thread_count < 1 || count < 0 || input->size() != static_cast<std::size_t>(count) ||
        (count != 0 && !output) || !hasFinitePoints(*input))
        return invalid_argument;
    if (count == 0)
        return 0;

    try
    {
        FpfhCloud descriptors;
        const int status = computeFpfh(view(input), normal_radius, feature_radius, descriptors, nullptr, thread_count);
        if (status < 0)
            return status;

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
    return cloudEstimateNormalsIndicesWithThreads(input, radius, indices, index_count, output, output_count, 1);
}

PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormalsIndicesWithThreads(
    const Cloud* input, double radius, const int* indices, int index_count,
    float* output, int output_count, int thread_count)
{
    if (!input || thread_count < 1 || radius <= 0.0 || index_count < 0 || output_count < 0 ||
        static_cast<std::size_t>(output_count) != static_cast<std::size_t>(index_count) * 4 ||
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
        const auto subset = std::make_shared<pcl::Indices>(indices, indices + index_count);
        const auto normals = computeNormals(view(input), thread_count, radius, 0, subset);
        if (normals->size() != static_cast<std::size_t>(index_count))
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
    return cloudComputeKeypointFeaturesWithThreads(input, normals_pointer, radius, indices, count, frames, descriptors, 1);
}

PCL_CSHARP_EXPORT int __stdcall cloudComputeKeypointFeaturesWithThreads(
    const Cloud* input, const void* normals_pointer, double radius, const int* indices, int count,
    float* frames, float* descriptors, int thread_count)
{
    const auto* normals = static_cast<const NormalCloud*>(normals_pointer);
    if (!input || !normals || thread_count < 1 || !(radius > 0) || !std::isfinite(radius) || count < 0 ||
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

        pcl::PointCloud<pcl::SHOT352> result;
        computeFeature<ShotEstimator, ShotEstimatorOmp>(thread_count, axes->size(), [&](ShotEstimator& shot)
        {
            shot.setInputCloud(source);
            shot.setInputNormals(normalView);
            if (indices) shot.setIndices(selected);
            shot.setInputReferenceFrames(axes);
            shot.setRadiusSearch(radius);
            shot.setLRFRadius(radius);
            shot.compute(result);
        });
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
