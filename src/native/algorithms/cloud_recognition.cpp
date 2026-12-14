#include "cloud_algorithms.h"

#include <pcl/correspondence.h>
#include <pcl/features/board.h>
#include <pcl/recognition/cg/geometric_consistency.h>
#include <pcl/recognition/cg/hough_3d.h>

#include <Eigen/Geometry>

#include <cmath>

#include <vector>

using namespace pcl_csharp;

namespace
{
    using NormalCloud = pcl::PointCloud<pcl::Normal>;
    using ReferenceFrameCloud = pcl::PointCloud<pcl::ReferenceFrame>;

    bool buildCorrespondences(
        const int* query, const int* match, const float* distances, int count,
        int modelSize, int sceneSize, pcl::Correspondences& correspondences)
    {
        if (count < 0 || (count > 0 && (!query || !match || !distances)))
            return false;

        correspondences.clear();
        correspondences.reserve(static_cast<std::size_t>(count));
        for (int i = 0; i < count; ++i)
        {
            if (query[i] < 0 || query[i] >= modelSize ||
                match[i] < 0 || match[i] >= sceneSize ||
                !(distances[i] >= 0.0f))
                return false;
            correspondences.emplace_back(query[i], match[i], distances[i]);
        }
        return true;
    }

    ReferenceFrameCloud::Ptr computeFrames(
        const Cloud::ConstPtr& cloud, const NormalCloud::Ptr& normals, double radius)
    {
        pcl::BOARDLocalReferenceFrameEstimation<pcl::PointXYZ, pcl::Normal, pcl::ReferenceFrame> estimator;
        estimator.setInputCloud(cloud);
        estimator.setInputNormals(normals);
        estimator.setRadiusSearch(static_cast<float>(radius));

        ReferenceFrameCloud::Ptr frames(new ReferenceFrameCloud);
        estimator.compute(*frames);

        // BOARD can reject border or under-constrained points. Hough voting only
        // needs a consistent frame, so fall back to a normal-aligned frame.
        for (std::size_t i = 0; i < frames->size(); ++i)
        {
            auto& frame = (*frames)[i];
            const bool valid = std::isfinite(frame.x_axis[0]) && std::isfinite(frame.x_axis[1]) &&
                std::isfinite(frame.x_axis[2]) && std::isfinite(frame.y_axis[0]) &&
                std::isfinite(frame.y_axis[1]) && std::isfinite(frame.y_axis[2]) &&
                std::isfinite(frame.z_axis[0]) && std::isfinite(frame.z_axis[1]) &&
                std::isfinite(frame.z_axis[2]);
            if (valid)
                continue;

            const auto& normal = normals->points[i];
            Eigen::Vector3f z(normal.normal_x, normal.normal_y, normal.normal_z);
            if (!(z.norm() > 1e-6f))
                z = Eigen::Vector3f::UnitZ();
            z.normalize();
            const Eigen::Vector3f helper = std::abs(z.x()) < 0.9f
                ? Eigen::Vector3f::UnitX()
                : Eigen::Vector3f::UnitY();
            const Eigen::Vector3f x = helper.cross(z).normalized();
            const Eigen::Vector3f y = z.cross(x);
            for (int axis = 0; axis < 3; ++axis)
            {
                frame.x_axis[axis] = x[axis];
                frame.y_axis[axis] = y[axis];
                frame.z_axis[axis] = z[axis];
            }
        }
        return frames;
    }

    template <typename TransformAllocator>
    int writeOutput(
        const std::vector<pcl::Correspondences>& clusters,
        const std::vector<Eigen::Matrix4f, TransformAllocator>& transformations,
        int* offsets, int offsetCapacity,
        int* query, int* match, float* distances, int correspondenceCapacity,
        float* transforms, int transformCapacity)
    {
        if (offsets == nullptr || offsetCapacity < static_cast<int>(clusters.size()) + 1 ||
            transforms == nullptr || transformCapacity < static_cast<int>(clusters.size()) * 16)
            return invalid_argument;

        int total = 0;
        for (const auto& cluster : clusters)
            total += static_cast<int>(cluster.size());
        if (total > correspondenceCapacity ||
            (total > 0 && (!query || !match || !distances)))
            return invalid_argument;

        int index = 0;
        for (std::size_t clusterIndex = 0; clusterIndex < clusters.size(); ++clusterIndex)
        {
            offsets[clusterIndex] = index;
            for (const auto& correspondence : clusters[clusterIndex])
            {
                query[index] = correspondence.index_query;
                match[index] = correspondence.index_match;
                distances[index] = correspondence.distance;
                ++index;
            }

            const auto& transform = transformations[clusterIndex];
            for (int r = 0; r < 4; ++r)
                for (int c = 0; c < 4; ++c)
                    transforms[clusterIndex * 16 + r * 4 + c] = transform(r, c);
        }
        offsets[clusters.size()] = index;

        return static_cast<int>(clusters.size());
    }
}

static int voteHough(
    const Cloud::ConstPtr& modelCloud, const ReferenceFrameCloud::Ptr& modelFrames,
    const Cloud::ConstPtr& sceneCloud, const ReferenceFrameCloud::Ptr& sceneFrames,
    const pcl::Correspondences& correspondences, double binSize, double houghThreshold,
    int* clusterOffsets, int offsetCapacity,
    int* clusterQuery, int* clusterMatch, float* clusterDistances, int correspondenceCapacity,
    float* transforms, int transformCapacity)
{
    pcl::Hough3DGrouping<pcl::PointXYZ, pcl::PointXYZ, pcl::ReferenceFrame, pcl::ReferenceFrame> grouping;
    grouping.setInputCloud(modelCloud);
    grouping.setInputRf(modelFrames);
    grouping.setSceneCloud(sceneCloud);
    grouping.setSceneRf(sceneFrames);
    grouping.setModelSceneCorrespondences(
        pcl::CorrespondencesConstPtr(new pcl::Correspondences(correspondences)));
    grouping.setHoughBinSize(binSize);
    grouping.setHoughThreshold(houghThreshold);

    std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>> transformations;
    std::vector<pcl::Correspondences> clusters;
    grouping.recognize(transformations, clusters);
    if (transformations.size() != clusters.size())
        return -5;

    return writeOutput(
        clusters, transformations, clusterOffsets, offsetCapacity,
        clusterQuery, clusterMatch, clusterDistances, correspondenceCapacity,
        transforms, transformCapacity);
}

PCL_CSHARP_EXPORT int __stdcall hough3DGroupingWithFrames(
    const Cloud* model, const float* modelAxes,
    const Cloud* scene, const float* sceneAxes,
    const int* query, const int* match, const float* distances, int correspondenceCount,
    double binSize, double houghThreshold,
    int* clusterOffsets, int offsetCapacity,
    int* clusterQuery, int* clusterMatch, float* clusterDistances, int correspondenceCapacity,
    float* transforms, int transformCapacity)
{
    if (!model || !scene || !modelAxes || !sceneAxes || !hasFinitePoints(*model) || !hasFinitePoints(*scene) ||
        !(binSize > 0) || !std::isfinite(binSize) || !(houghThreshold > 0) || !std::isfinite(houghThreshold))
        return invalid_argument;
    try
    {
        pcl::Correspondences pairs;
        if (!buildCorrespondences(query, match, distances, correspondenceCount,
            static_cast<int>(model->size()), static_cast<int>(scene->size()), pairs)) return invalid_argument;
        auto load = [](const float* data, std::size_t count) {
            auto frames = std::make_shared<ReferenceFrameCloud>();
            frames->resize(count);
            for (std::size_t i = 0; i < count; ++i)
                std::copy_n(data + i * 9, 9, (*frames)[i].rf);
            return frames;
        };
        auto m = load(modelAxes, model->size());
        auto s = load(sceneAxes, scene->size());
        auto invalid = [](const pcl::ReferenceFrame& frame) {
            return !std::all_of(frame.rf, frame.rf + 9, [](float x) { return std::isfinite(x); });
        };
        pairs.erase(std::remove_if(pairs.begin(), pairs.end(), [&](const pcl::Correspondence& p) {
            return invalid((*m)[p.index_query]) || invalid((*s)[p.index_match]);
        }), pairs.end());
        if (pairs.size() < 3) return 0;
        return voteHough(view(model), m, view(scene), s, pairs, binSize, houghThreshold,
            clusterOffsets, offsetCapacity, clusterQuery, clusterMatch, clusterDistances,
            correspondenceCapacity, transforms, transformCapacity);
    }
    catch (...) { return algorithm_failed; }
}

PCL_CSHARP_EXPORT int __stdcall hough3DGrouping(
    const Cloud* model, const void* modelNormalsPointer,
    const Cloud* scene, const void* sceneNormalsPointer,
    const int* query, const int* match, const float* distances, int correspondenceCount,
    double rfRadius, double houghThreshold,
    int* clusterOffsets, int offsetCapacity,
    int* clusterQuery, int* clusterMatch, float* clusterDistances, int correspondenceCapacity,
    float* transforms, int transformCapacity)
{
    const auto* modelNormals = static_cast<const NormalCloud*>(modelNormalsPointer);
    const auto* sceneNormals = static_cast<const NormalCloud*>(sceneNormalsPointer);
    if (!model || !scene || !modelNormals || !sceneNormals ||
        modelNormals->size() != model->size() ||
        sceneNormals->size() != scene->size() ||
        !(rfRadius > 0.0) || !std::isfinite(rfRadius) ||
        !(houghThreshold > 0.0) || !std::isfinite(houghThreshold))
        return invalid_argument;

    try
    {
        pcl::Correspondences correspondences;
        if (!buildCorrespondences(
            query, match, distances, correspondenceCount,
            static_cast<int>(model->size()), static_cast<int>(scene->size()), correspondences))
            return invalid_argument;

        const auto modelCloud = view(model);
        const auto sceneCloud = view(scene);
        auto modelNormalCopy = NormalCloud::Ptr(new NormalCloud(*modelNormals));
        auto sceneNormalCopy = NormalCloud::Ptr(new NormalCloud(*sceneNormals));

        const auto modelFrames = computeFrames(modelCloud, modelNormalCopy, rfRadius);
        const auto sceneFrames = computeFrames(sceneCloud, sceneNormalCopy, rfRadius);
        if (modelFrames->size() != model->size() || sceneFrames->size() != scene->size())
            return -3;

        return voteHough(modelCloud, modelFrames, sceneCloud, sceneFrames, correspondences, 1.0, houghThreshold,
            clusterOffsets, offsetCapacity, clusterQuery, clusterMatch, clusterDistances,
            correspondenceCapacity, transforms, transformCapacity);
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall geometricConsistencyGrouping(
    const Cloud* model, const Cloud* scene,
    const int* query, const int* match, const float* distances, int correspondenceCount,
    double gcSize, int gcThreshold,
    int* clusterOffsets, int offsetCapacity,
    int* clusterQuery, int* clusterMatch, float* clusterDistances, int correspondenceCapacity,
    float* transforms, int transformCapacity)
{
    if (!model || !scene || !(gcSize > 0.0) || !std::isfinite(gcSize) || gcThreshold < 3)
        return invalid_argument;

    try
    {
        pcl::Correspondences correspondences;
        if (!buildCorrespondences(
            query, match, distances, correspondenceCount,
            static_cast<int>(model->size()), static_cast<int>(scene->size()), correspondences))
            return invalid_argument;

        pcl::GeometricConsistencyGrouping<pcl::PointXYZ, pcl::PointXYZ> grouping;
        grouping.setInputCloud(view(model));
        grouping.setSceneCloud(view(scene));
        grouping.setModelSceneCorrespondences(
            pcl::CorrespondencesConstPtr(new pcl::Correspondences(correspondences)));
        grouping.setGCSize(gcSize);
        grouping.setGCThreshold(gcThreshold);

        std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>> transformations;
        std::vector<pcl::Correspondences> clusters;
        if (!grouping.recognize(transformations, clusters))
            return algorithm_failed;
        if (transformations.size() != clusters.size())
            return algorithm_failed;

        return writeOutput(
            clusters, transformations, clusterOffsets, offsetCapacity,
            clusterQuery, clusterMatch, clusterDistances, correspondenceCapacity,
            transforms, transformCapacity);
    }
    catch (...)
    {
        return algorithm_failed;
    }
}
