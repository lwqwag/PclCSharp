#include "pcl_csharp/cloud_api.h"

#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/octree/octree_search.h>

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

PCL_CSHARP_EXPORT void* __stdcall kdTreeIndexCreate(const pcl_csharp::Cloud* input)
{
    if (!input)
        return nullptr;

    try
    {
        auto handle = std::make_unique<KdTreeIndex>();
        handle->cloud = copyCloud(input);
        handle->tree.setInputCloud(handle->cloud);
        return handle.release();
    }
    catch (...)
    {
        return nullptr;
    }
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

PCL_CSHARP_EXPORT void* __stdcall octreeIndexCreate(const pcl_csharp::Cloud* input, float resolution)
{
    if (!input || resolution <= 0.0f)
        return nullptr;

    try
    {
        auto handle = std::make_unique<OctreeIndex>();
        handle->cloud = copyCloud(input);
        handle->tree = std::make_unique<pcl::octree::OctreePointCloudSearch<pcl::PointXYZ>>(resolution);
        handle->tree->setInputCloud(handle->cloud);
        handle->tree->addPointsFromInputCloud();
        return handle.release();
    }
    catch (...)
    {
        return nullptr;
    }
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
        const int found = handle->tree->voxelSearch(pcl::PointXYZ(x, y, z), indices);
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
