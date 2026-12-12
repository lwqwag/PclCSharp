#include "pcl_csharp/cloud_api.h"

#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/octree/octree_pointcloud_changedetector.h>
#include <pcl/octree/octree_search.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

namespace
{
    using Cloud = pcl::PointCloud<pcl::PointXYZ>;

    struct KdTreeIndex
    {
        Cloud::Ptr cloud;
        pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    };

    struct OctreeIndex
    {
        Cloud::Ptr cloud;
        std::unique_ptr<pcl::octree::OctreePointCloudSearch<pcl::PointXYZ>> tree;
    };

    using ChangeTree = pcl::octree::OctreePointCloudChangeDetector<pcl::PointXYZ>;
    struct ChangeDetector
    {
        double resolution;
        double halfExtent = 0;
        std::unique_ptr<ChangeTree> tree;
        Cloud::Ptr previous;
    };

    // PCL stores original row numbers in both indices. Own the selection so
    // subsequent caller edits cannot invalidate the search tree.
    std::shared_ptr<pcl::Indices> selectedRows(const Cloud& input, const int* subset, int count)
    {
        if (!subset || count <= 0) return {};
        auto rows = std::make_shared<pcl::Indices>(subset, subset + count);
        std::sort(rows->begin(), rows->end());
        rows->erase(std::unique(rows->begin(), rows->end()), rows->end());
        for (int i : *rows)
        {
            if (i < 0 || static_cast<std::size_t>(i) >= input.size()) return {};
            const auto& p = input[i];
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return {};
        }
        return rows;
    }

    Cloud::Ptr copyCloud(const Cloud* input)
    {
        Cloud::Ptr cloud(new Cloud(*input));
        if (static_cast<std::size_t>(cloud->width) * cloud->height != cloud->size())
        {
            cloud->width = static_cast<std::uint32_t>(cloud->size());
            cloud->height = cloud->empty() ? 0 : 1;
        }
        return cloud;
    }
}

PCL_CSHARP_EXPORT void* __stdcall octreeChangeCreate(double resolution)
{
    if (!(resolution > 0) || !std::isfinite(resolution)) return nullptr;
    try { return new ChangeDetector{resolution}; }
    catch (...) { return nullptr; }
}

PCL_CSHARP_EXPORT void __stdcall octreeChangeDestroy(void* detector)
{
    delete static_cast<ChangeDetector*>(detector);
}

PCL_CSHARP_EXPORT int __stdcall octreeChangeReset(void* detector)
{
    auto* state = static_cast<ChangeDetector*>(detector);
    if (!state) return pcl_csharp::invalid_argument;
    state->tree.reset();
    state->previous.reset();
    state->halfExtent = 0;
    return 0;
}

PCL_CSHARP_EXPORT int __stdcall octreeChangeUpdate(void* detector, const Cloud* input,
    int min_points_per_voxel, int* out_indices, int capacity)
{
    auto* state = static_cast<ChangeDetector*>(detector);
    if (!state || !input || min_points_per_voxel < 1 || capacity < 0 ||
        input->size() > static_cast<std::size_t>(capacity) || (!input->empty() && !out_indices))
        return pcl_csharp::invalid_argument;

    // Keep voxel boundaries anchored to the world origin. PCL expands one
    // buffer at a time, so rebuild both on growth instead of shifting one root.
    double extent = 0;
    for (const auto& p : *input)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            return pcl_csharp::invalid_argument;
        extent = std::max(extent, static_cast<double>(p.getVector3fMap().cwiseAbs().maxCoeff()));
    }
    double half = state->resolution;
    // PCL uses a signed 1 << depth and subtracts float epsilon before sizing.
    for (int depth = 1; half <= extent || half < 2 * std::numeric_limits<float>::epsilon(); ++depth)
    {
        if (depth >= 30) return pcl_csharp::invalid_argument;
        half *= 2;
    }
    if (!std::isfinite(2 * half)) return pcl_csharp::invalid_argument;

    try
    {
        auto current = copyCloud(input);
        if (!state->tree || half > state->halfExtent)
        {
            auto tree = std::make_unique<ChangeTree>(state->resolution);
            tree->defineBoundingBox(-half, -half, -half, half, half, half);
            if (state->previous)
            {
                tree->setInputCloud(state->previous);
                tree->addPointsFromInputCloud();
            }
            state->tree = std::move(tree);
            state->halfExtent = half;
        }
        if (state->previous) state->tree->switchBuffers();
        state->tree->setInputCloud(current);
        state->tree->addPointsFromInputCloud();
        pcl::Indices indices;
        if (state->previous)
            state->tree->getPointIndicesFromNewVoxels(indices, min_points_per_voxel);
        if (indices.size() > input->size())
        {
            octreeChangeReset(detector);
            return pcl_csharp::algorithm_failed;
        }
        state->previous = std::move(current);
        std::sort(indices.begin(), indices.end());
        if (!indices.empty()) std::copy(indices.begin(), indices.end(), out_indices);
        return static_cast<int>(indices.size());
    }
    catch (...)
    {
        octreeChangeReset(detector);
        return pcl_csharp::algorithm_failed;
    }
}

static void* kdTreeIndexCreateCore(const pcl_csharp::Cloud* input, const int* subset, int count)
{
    if (!input)
        return nullptr;

    try
    {
        auto rows = selectedRows(*input, subset, count);
        if (count != 0 && !rows) return nullptr;
        auto handle = std::make_unique<KdTreeIndex>();
        handle->cloud = copyCloud(input);
        handle->tree.setInputCloud(handle->cloud, rows);
        return handle.release();
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void* __stdcall kdTreeIndexCreate(const pcl_csharp::Cloud* input)
{
    return kdTreeIndexCreateCore(input, nullptr, 0);
}

PCL_CSHARP_EXPORT void* __stdcall kdTreeIndexCreateSubset(const pcl_csharp::Cloud* input, const int* subset, int count)
{
    if (!subset || count <= 0) return nullptr;
    return kdTreeIndexCreateCore(input, subset, count);
}

PCL_CSHARP_EXPORT void __stdcall kdTreeIndexDestroy(void* index)
{
    delete static_cast<KdTreeIndex*>(index);
}

PCL_CSHARP_EXPORT int __stdcall kdTreeIndexNearestKSearch(
    void* index, float x, float y, float z, int k, int* out_indices, float* out_sqdist)
{
    auto* handle = static_cast<KdTreeIndex*>(index);
    if (!handle || k <= 0 || !out_indices || !out_sqdist)
        return -1;

    try
    {
        std::vector<int> indices(static_cast<std::size_t>(k));
        std::vector<float> sqdist(static_cast<std::size_t>(k));
        const int found = handle->tree.nearestKSearch(pcl::PointXYZ(x, y, z), k, indices, sqdist);
        const int copy_count = found < k ? found : k;
        for (int i = 0; i < copy_count; ++i)
        {
            out_indices[i] = indices[static_cast<std::size_t>(i)];
            out_sqdist[i] = sqdist[static_cast<std::size_t>(i)];
        }
        return copy_count;
    }
    catch (...)
    {
        return -1;
    }
}

PCL_CSHARP_EXPORT int __stdcall kdTreeIndexRadiusSearch(
    void* index, float x, float y, float z, float radius, int max_nn, int* out_indices, float* out_sqdist)
{
    auto* handle = static_cast<KdTreeIndex*>(index);
    if (!handle || radius <= 0.0f || max_nn <= 0 || !out_indices || !out_sqdist)
        return -1;

    try
    {
        std::vector<int> indices;
        std::vector<float> sqdist;
        const int found = handle->tree.radiusSearch(
            pcl::PointXYZ(x, y, z), radius, indices, sqdist, static_cast<unsigned int>(max_nn));
        const int copy_count = found < max_nn ? found : max_nn;
        for (int i = 0; i < copy_count; ++i)
        {
            out_indices[i] = indices[static_cast<std::size_t>(i)];
            out_sqdist[i] = sqdist[static_cast<std::size_t>(i)];
        }
        return copy_count;
    }
    catch (...)
    {
        return -1;
    }
}

static void* octreeIndexCreateCore(const pcl_csharp::Cloud* input, float resolution, const int* subset, int count)
{
    if (!input || !std::isfinite(resolution) || resolution <= 0.0f)
        return nullptr;

    try
    {
        auto rows = selectedRows(*input, subset, count);
        if (count != 0 && !rows) return nullptr;
        auto handle = std::make_unique<OctreeIndex>();
        handle->cloud = copyCloud(input);
        handle->tree = std::make_unique<pcl::octree::OctreePointCloudSearch<pcl::PointXYZ>>(resolution);
        handle->tree->setInputCloud(handle->cloud, rows);
        handle->tree->addPointsFromInputCloud();
        return handle.release();
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void* __stdcall octreeIndexCreate(const pcl_csharp::Cloud* input, float resolution)
{
    return octreeIndexCreateCore(input, resolution, nullptr, 0);
}

PCL_CSHARP_EXPORT void* __stdcall octreeIndexCreateSubset(const pcl_csharp::Cloud* input, float resolution, const int* subset, int count)
{
    if (!subset || count <= 0) return nullptr;
    return octreeIndexCreateCore(input, resolution, subset, count);
}

PCL_CSHARP_EXPORT void __stdcall octreeIndexDestroy(void* index)
{
    delete static_cast<OctreeIndex*>(index);
}

PCL_CSHARP_EXPORT int __stdcall octreeIndexNearestKSearch(
    void* index, float x, float y, float z, int k, int* out_indices, float* out_sqdist)
{
    auto* handle = static_cast<OctreeIndex*>(index);
    if (!handle || !handle->tree || k <= 0 || !out_indices || !out_sqdist)
        return -1;

    try
    {
        std::vector<int> indices(static_cast<std::size_t>(k));
        std::vector<float> sqdist(static_cast<std::size_t>(k));
        const int found = handle->tree->nearestKSearch(pcl::PointXYZ(x, y, z), k, indices, sqdist);
        const int copy_count = found < k ? found : k;
        for (int i = 0; i < copy_count; ++i)
        {
            out_indices[i] = indices[static_cast<std::size_t>(i)];
            out_sqdist[i] = sqdist[static_cast<std::size_t>(i)];
        }
        return copy_count;
    }
    catch (...)
    {
        return -1;
    }
}

PCL_CSHARP_EXPORT int __stdcall octreeIndexRadiusSearch(
    void* index, float x, float y, float z, float radius, int max_nn, int* out_indices, float* out_sqdist)
{
    auto* handle = static_cast<OctreeIndex*>(index);
    if (!handle || !handle->tree || radius <= 0.0f || max_nn <= 0 || !out_indices || !out_sqdist)
        return -1;

    try
    {
        std::vector<int> indices;
        std::vector<float> sqdist;
        const int found = handle->tree->radiusSearch(
            pcl::PointXYZ(x, y, z), radius, indices, sqdist, static_cast<unsigned int>(max_nn));
        const int copy_count = found < max_nn ? found : max_nn;
        for (int i = 0; i < copy_count; ++i)
        {
            out_indices[i] = indices[static_cast<std::size_t>(i)];
            out_sqdist[i] = sqdist[static_cast<std::size_t>(i)];
        }
        return copy_count;
    }
    catch (...)
    {
        return -1;
    }
}

PCL_CSHARP_EXPORT int __stdcall octreeIndexVoxelSearch(
    void* index, float x, float y, float z, int* out_indices, int capacity)
{
    auto* handle = static_cast<OctreeIndex*>(index);
    if (!handle || !handle->tree || capacity < 0 || (capacity > 0 && !out_indices))
        return -1;

    try
    {
        std::vector<int> indices;
        double minX, minY, minZ, maxX, maxY, maxZ;
        handle->tree->getBoundingBox(minX, minY, minZ, maxX, maxY, maxZ);
        if (!(x >= minX && x < maxX && y >= minY && y < maxY && z >= minZ && z < maxZ)) return 0;
        if (!handle->tree->voxelSearch(pcl::PointXYZ(x, y, z), indices)) return 0;
        const int found = static_cast<int>(indices.size());
        const int copy_count = found < capacity ? found : capacity;
        for (int i = 0; i < copy_count; ++i)
            out_indices[i] = indices[static_cast<std::size_t>(i)];
        return found;
    }
    catch (...)
    {
        return -1;
    }
}
