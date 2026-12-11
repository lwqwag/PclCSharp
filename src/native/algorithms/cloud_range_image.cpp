#include "cloud_algorithms.h"

#include <pcl/range_image/range_image.h>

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
