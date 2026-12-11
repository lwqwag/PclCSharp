#include "cloud_algorithms.h"

#include <pcl/features/narf_descriptor.h>
#include <pcl/features/range_image_border_extractor.h>
#include <pcl/keypoints/narf_keypoint.h>
#include <pcl/range_image/range_image.h>
#ifdef PCLCSHARP_HAS_VISUALIZATION
#include <pcl/visualization/range_image_visualizer.h>
#endif

#include <Eigen/Geometry>

#include <cmath>

using namespace pcl_csharp;

namespace
{
    struct RangeImageHandle
    {
        pcl::RangeImage image;
    };
}

PCL_CSHARP_EXPORT void* __stdcall rangeImageCreate(
    const Cloud* input, double angularResolution, double maxAngleWidth, double maxAngleHeight)
{
    if (!input || !(angularResolution > 0.0) || !std::isfinite(angularResolution) ||
        !(maxAngleWidth > 0.0) || !std::isfinite(maxAngleWidth) ||
        !(maxAngleHeight > 0.0) || !std::isfinite(maxAngleHeight))
        return nullptr;

    try
    {
        auto* handle = new RangeImageHandle;
        handle->image.createFromPointCloud(
            *view(input),
            static_cast<float>(angularResolution),
            static_cast<float>(maxAngleWidth),
            static_cast<float>(maxAngleHeight),
            Eigen::Affine3f::Identity(),
            pcl::RangeImage::CAMERA_FRAME,
            0.0f, 0.0f, 0);
        return handle;
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void __stdcall rangeImageDestroy(void* rangeImage)
{
    delete static_cast<RangeImageHandle*>(rangeImage);
}

PCL_CSHARP_EXPORT int __stdcall rangeImageWidth(void* rangeImage)
{
    auto* handle = static_cast<RangeImageHandle*>(rangeImage);
    return handle ? static_cast<int>(handle->image.width) : -1;
}

PCL_CSHARP_EXPORT int __stdcall rangeImageHeight(void* rangeImage)
{
    auto* handle = static_cast<RangeImageHandle*>(rangeImage);
    return handle ? static_cast<int>(handle->image.height) : -1;
}

PCL_CSHARP_EXPORT float __stdcall rangeImageAngularResolution(void* rangeImage)
{
    auto* handle = static_cast<RangeImageHandle*>(rangeImage);
    return handle ? handle->image.getAngularResolution() : 0.0f;
}

PCL_CSHARP_EXPORT int __stdcall rangeImageCopyRanges(
    void* rangeImage, float* output, int capacity)
{
    auto* handle = static_cast<RangeImageHandle*>(rangeImage);
    if (!handle || capacity < 0 || (capacity > 0 && !output))
        return invalid_argument;

    const int count = static_cast<int>(handle->image.size());
    if (count > capacity)
        return -count;
    for (int i = 0; i < count; ++i)
        output[i] = handle->image.points[static_cast<std::size_t>(i)].range;
    return count;
}

PCL_CSHARP_EXPORT int __stdcall rangeImageGetPoint(
    void* rangeImage, int x, int y, double* output)
{
    auto* handle = static_cast<RangeImageHandle*>(rangeImage);
    if (!handle || !output || x < 0 || y < 0 ||
        x >= static_cast<int>(handle->image.width) || y >= static_cast<int>(handle->image.height))
        return invalid_argument;

    const auto& point = handle->image.points[static_cast<std::size_t>(y) * handle->image.width + x];
    output[0] = point.x;
    output[1] = point.y;
    output[2] = point.z;
    output[3] = point.range;
    return 0;
}

PCL_CSHARP_EXPORT int __stdcall rangeImageBorderDescriptions(
    void* rangeImage, int* xy, int capacity)
{
    auto* handle = static_cast<RangeImageHandle*>(rangeImage);
    if (!handle || capacity < 0 || (capacity > 0 && !xy))
        return invalid_argument;

    try
    {
        pcl::RangeImageBorderExtractor extractor(&handle->image);
        pcl::PointCloud<pcl::BorderDescription> borders;
        extractor.compute(borders);
        if (borders.size() * 2 > static_cast<std::size_t>(capacity))
            return -static_cast<int>(borders.size() * 2);

        for (std::size_t i = 0; i < borders.size(); ++i)
        {
            xy[i * 2] = borders[i].x;
            xy[i * 2 + 1] = borders[i].y;
        }
        return static_cast<int>(borders.size());
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall narfKeypointIndices(
    void* rangeImage, double supportSize, double minInterest, int maxPoints, int* indices, int capacity)
{
    auto* handle = static_cast<RangeImageHandle*>(rangeImage);
    if (!handle || !(supportSize > 0.0) || !std::isfinite(supportSize) ||
        !(minInterest >= 0.0) || !std::isfinite(minInterest) || maxPoints < 0 ||
        capacity < 0 || (capacity > 0 && !indices))
        return invalid_argument;

    try
    {
        pcl::RangeImageBorderExtractor borderExtractor(&handle->image);
        pcl::NarfKeypoint keypoint(&borderExtractor, static_cast<float>(supportSize));
        keypoint.setRangeImage(&handle->image);
        keypoint.getParameters().min_interest_value = static_cast<float>(minInterest);
        if (maxPoints > 0)
            keypoint.getParameters().max_no_of_interest_points = maxPoints;

        pcl::PointCloud<int> keypoints;
        keypoint.compute(keypoints);

        const auto& interestImage = keypoint.getIsInterestPointImage();
        int count = 0;
        for (bool isInterest : interestImage)
        {
            if (isInterest)
                ++count;
        }
        if (count > capacity)
            return -count;

        int index = 0;
        for (std::size_t i = 0; i < interestImage.size(); ++i)
        {
            if (interestImage[i])
                indices[index++] = static_cast<int>(i);
        }
        return count;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall narfDescriptors(
    void* rangeImage, const int* indices, int count, double supportSize,
    int rotationInvariant, float* output, int capacity)
{
    auto* handle = static_cast<RangeImageHandle*>(rangeImage);
    if (!handle || !indices || count < 0 || !(supportSize > 0.0) ||
        !std::isfinite(supportSize) || capacity < 0 || (capacity > 0 && !output))
        return invalid_argument;

    try
    {
        pcl::Indices selected(indices, indices + count);
        pcl::NarfDescriptor descriptor(&handle->image, &selected);
        descriptor.getParameters().support_size = static_cast<float>(supportSize);
        descriptor.getParameters().rotation_invariant = rotationInvariant != 0;

        pcl::PointCloud<pcl::Narf36> descriptors;
        descriptor.compute(descriptors);
        if (descriptors.size() * 42 > static_cast<std::size_t>(capacity))
            return -static_cast<int>(descriptors.size() * 42);

        for (const auto& item : descriptors)
        {
            *output++ = item.x;
            *output++ = item.y;
            *output++ = item.z;
            *output++ = item.roll;
            *output++ = item.pitch;
            *output++ = item.yaw;
            output = std::copy_n(item.descriptor, 36, output);
        }
        return static_cast<int>(descriptors.size());
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

#ifdef PCLCSHARP_HAS_VISUALIZATION
PCL_CSHARP_EXPORT int __stdcall rangeImageVisualizerShow(
    void* rangeImage, double minValue, double maxValue, int grayscale, const char* title)
{
    auto* handle = static_cast<RangeImageHandle*>(rangeImage);
    if (!handle || !std::isfinite(minValue) || !std::isfinite(maxValue) || minValue > maxValue)
        return invalid_argument;

    try
    {
        pcl::visualization::RangeImageVisualizer viewer(title ? title : "Range Image");
        viewer.showRangeImage(
            handle->image, static_cast<float>(minValue), static_cast<float>(maxValue), grayscale != 0);
        viewer.spin();
        return 0;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}
#endif

PCL_CSHARP_EXPORT int __stdcall rangeImageBorderDescriptionsEx(
    void* rangeImage, int* values, int capacity)
{
    auto* handle = static_cast<RangeImageHandle*>(rangeImage);
    if (!handle || capacity < 0 || (capacity > 0 && !values))
        return invalid_argument;

    try
    {
        pcl::RangeImageBorderExtractor extractor(&handle->image);
        pcl::PointCloud<pcl::BorderDescription> borders;
        extractor.compute(borders);
        if (borders.size() * 3 > static_cast<std::size_t>(capacity))
            return -static_cast<int>(borders.size() * 3);

        for (std::size_t i = 0; i < borders.size(); ++i)
        {
            values[i * 3] = borders[i].x;
            values[i * 3 + 1] = borders[i].y;
            values[i * 3 + 2] = static_cast<int>(borders[i].traits.to_ulong());
        }
        return static_cast<int>(borders.size());
    }
    catch (...)
    {
        return algorithm_failed;
    }
}
