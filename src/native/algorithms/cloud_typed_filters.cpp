#include "pcl_csharp/cloud_api.h"

#include <pcl/filters/bilateral.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Geometry>

#include <cmath>
#include <limits>
#include <string>

namespace
{
    enum PointKind : int
    {
        XyzI = 1,
        XyzRgb = 2,
        XyzRgba = 3,
        PointNormal = 4
    };

    template <typename PointT>
    int voxelImpl(
        const pcl::PointCloud<PointT>* input, pcl::PointCloud<PointT>* output, double leafSize)
    {
        if (!input || !output || !(leafSize > 0.0) || !std::isfinite(leafSize) ||
            leafSize > static_cast<double>(std::numeric_limits<float>::max()))
            return pcl_csharp::invalid_argument;

        try
        {
            typename pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>(*input));
            pcl::VoxelGrid<PointT> filter;
            filter.setInputCloud(cloud);
            const float leaf = static_cast<float>(leafSize);
            filter.setLeafSize(leaf, leaf, leaf);
            filter.filter(*output);
            return 0;
        }
        catch (...)
        {
            return pcl_csharp::algorithm_failed;
        }
    }

    template <typename PointT>
    int statisticalImpl(
        const pcl::PointCloud<PointT>* input, pcl::PointCloud<PointT>* output,
        int meanK, float stddevMultiplier, int negative)
    {
        if (!input || !output || meanK <= 0 || !(stddevMultiplier > 0.0f) ||
            !std::isfinite(stddevMultiplier))
            return pcl_csharp::invalid_argument;

        try
        {
            typename pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>(*input));
            pcl::StatisticalOutlierRemoval<PointT> filter;
            filter.setInputCloud(cloud);
            filter.setMeanK(meanK);
            filter.setStddevMulThresh(stddevMultiplier);
            filter.setNegative(negative != 0);
            filter.filter(*output);
            return 0;
        }
        catch (...)
        {
            return pcl_csharp::algorithm_failed;
        }
    }

    template <typename PointT>
    int radiusImpl(
        const pcl::PointCloud<PointT>* input, pcl::PointCloud<PointT>* output,
        double radius, int minNeighbors, int negative)
    {
        if (!input || !output || !(radius > 0.0) || !std::isfinite(radius) ||
            radius > static_cast<double>(std::numeric_limits<float>::max()) || minNeighbors < 1)
            return pcl_csharp::invalid_argument;

        try
        {
            typename pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>(*input));
            pcl::RadiusOutlierRemoval<PointT> filter;
            filter.setInputCloud(cloud);
            filter.setRadiusSearch(static_cast<float>(radius));
            filter.setMinNeighborsInRadius(minNeighbors);
            filter.setNegative(negative != 0);
            filter.filter(*output);
            return 0;
        }
        catch (...)
        {
            return pcl_csharp::algorithm_failed;
        }
    }

    template <typename PointT>
    int passThroughImpl(
        const pcl::PointCloud<PointT>* input, pcl::PointCloud<PointT>* output,
        const char* fieldName, double limitMin, double limitMax)
    {
        if (!input || !output || !fieldName || fieldName[0] == '\0' ||
            !std::isfinite(limitMin) || !std::isfinite(limitMax) || limitMin > limitMax)
            return pcl_csharp::invalid_argument;

        try
        {
            typename pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>(*input));
            pcl::PassThrough<PointT> filter;
            filter.setInputCloud(cloud);
            filter.setFilterFieldName(fieldName);
            filter.setFilterLimits(static_cast<float>(limitMin), static_cast<float>(limitMax));
            filter.filter(*output);
            return 0;
        }
        catch (...)
        {
            return pcl_csharp::algorithm_failed;
        }
    }

    template <typename PointT>
    int cropBoxImpl(
        const pcl::PointCloud<PointT>* input, pcl::PointCloud<PointT>* output,
        double minX, double minY, double minZ, double maxX, double maxY, double maxZ, int negative)
    {
        if (!input || !output ||
            !std::isfinite(minX) || !std::isfinite(minY) || !std::isfinite(minZ) ||
            !std::isfinite(maxX) || !std::isfinite(maxY) || !std::isfinite(maxZ) ||
            minX > maxX || minY > maxY || minZ > maxZ)
            return pcl_csharp::invalid_argument;

        try
        {
            typename pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>(*input));
            pcl::CropBox<PointT> filter;
            filter.setInputCloud(cloud);
            filter.setMin(Eigen::Vector4f(
                static_cast<float>(minX), static_cast<float>(minY), static_cast<float>(minZ), 1.0f));
            filter.setMax(Eigen::Vector4f(
                static_cast<float>(maxX), static_cast<float>(maxY), static_cast<float>(maxZ), 1.0f));
            filter.setNegative(negative != 0);
            filter.filter(*output);
            return 0;
        }
        catch (...)
        {
            return pcl_csharp::algorithm_failed;
        }
    }
}

PCL_CSHARP_EXPORT int __stdcall typedFilterVoxel(void* input, void* output, int kind, double leafSize)
{
    switch (kind)
    {
        case XyzI:
            return voxelImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZI>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZI>*>(output), leafSize);
        case XyzRgb:
            return voxelImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZRGB>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZRGB>*>(output), leafSize);
        case XyzRgba:
            return voxelImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZRGBA>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZRGBA>*>(output), leafSize);
        case PointNormal:
            return voxelImpl(
                static_cast<const pcl::PointCloud<pcl::PointNormal>*>(input),
                static_cast<pcl::PointCloud<pcl::PointNormal>*>(output), leafSize);
        default:
            return pcl_csharp::invalid_argument;
    }
}

PCL_CSHARP_EXPORT int __stdcall typedFilterStatistical(
    void* input, void* output, int kind, int meanK, float stddevMultiplier, int negative)
{
    switch (kind)
    {
        case XyzI:
            return statisticalImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZI>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZI>*>(output), meanK, stddevMultiplier, negative);
        case XyzRgb:
            return statisticalImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZRGB>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZRGB>*>(output), meanK, stddevMultiplier, negative);
        case XyzRgba:
            return statisticalImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZRGBA>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZRGBA>*>(output), meanK, stddevMultiplier, negative);
        case PointNormal:
            return statisticalImpl(
                static_cast<const pcl::PointCloud<pcl::PointNormal>*>(input),
                static_cast<pcl::PointCloud<pcl::PointNormal>*>(output), meanK, stddevMultiplier, negative);
        default:
            return pcl_csharp::invalid_argument;
    }
}

PCL_CSHARP_EXPORT int __stdcall typedFilterRadius(
    void* input, void* output, int kind, double radius, int minNeighbors, int negative)
{
    switch (kind)
    {
        case XyzI:
            return radiusImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZI>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZI>*>(output), radius, minNeighbors, negative);
        case XyzRgb:
            return radiusImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZRGB>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZRGB>*>(output), radius, minNeighbors, negative);
        case XyzRgba:
            return radiusImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZRGBA>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZRGBA>*>(output), radius, minNeighbors, negative);
        case PointNormal:
            return radiusImpl(
                static_cast<const pcl::PointCloud<pcl::PointNormal>*>(input),
                static_cast<pcl::PointCloud<pcl::PointNormal>*>(output), radius, minNeighbors, negative);
        default:
            return pcl_csharp::invalid_argument;
    }
}

PCL_CSHARP_EXPORT int __stdcall typedFilterPassThrough(
    void* input, void* output, int kind, const char* fieldName, double limitMin, double limitMax)
{
    switch (kind)
    {
        case XyzI:
            return passThroughImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZI>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZI>*>(output), fieldName, limitMin, limitMax);
        case XyzRgb:
            return passThroughImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZRGB>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZRGB>*>(output), fieldName, limitMin, limitMax);
        case XyzRgba:
            return passThroughImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZRGBA>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZRGBA>*>(output), fieldName, limitMin, limitMax);
        case PointNormal:
            return passThroughImpl(
                static_cast<const pcl::PointCloud<pcl::PointNormal>*>(input),
                static_cast<pcl::PointCloud<pcl::PointNormal>*>(output), fieldName, limitMin, limitMax);
        default:
            return pcl_csharp::invalid_argument;
    }
}

PCL_CSHARP_EXPORT int __stdcall typedFilterCropBox(
    void* input, void* output, int kind,
    double minX, double minY, double minZ, double maxX, double maxY, double maxZ, int negative)
{
    switch (kind)
    {
        case XyzI:
            return cropBoxImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZI>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZI>*>(output),
                minX, minY, minZ, maxX, maxY, maxZ, negative);
        case XyzRgb:
            return cropBoxImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZRGB>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZRGB>*>(output),
                minX, minY, minZ, maxX, maxY, maxZ, negative);
        case XyzRgba:
            return cropBoxImpl(
                static_cast<const pcl::PointCloud<pcl::PointXYZRGBA>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZRGBA>*>(output),
                minX, minY, minZ, maxX, maxY, maxZ, negative);
        case PointNormal:
            return cropBoxImpl(
                static_cast<const pcl::PointCloud<pcl::PointNormal>*>(input),
                static_cast<pcl::PointCloud<pcl::PointNormal>*>(output),
                minX, minY, minZ, maxX, maxY, maxZ, negative);
        default:
            return pcl_csharp::invalid_argument;
    }
}

PCL_CSHARP_EXPORT int __stdcall typedFilterBilateral(
    void* input, void* output, int kind, double sigmaS, double sigmaR)
{
    if (kind != XyzI || !input || !output ||
        !(sigmaS > 0.0) || !std::isfinite(sigmaS) ||
        !(sigmaR > 0.0) || !std::isfinite(sigmaR))
        return pcl_csharp::invalid_argument;

    try
    {
        const auto* source = static_cast<const pcl::PointCloud<pcl::PointXYZI>*>(input);
        auto* destination = static_cast<pcl::PointCloud<pcl::PointXYZI>*>(output);
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>(*source));
        pcl::BilateralFilter<pcl::PointXYZI> filter;
        filter.setInputCloud(cloud);
        filter.setHalfSize(sigmaS);
        filter.setStdDev(sigmaR);
        filter.filter(*destination);
        return 0;
    }
    catch (...)
    {
        return pcl_csharp::algorithm_failed;
    }
}
