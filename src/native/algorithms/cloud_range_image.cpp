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
#include <limits>
#include <memory>

using namespace pcl_csharp;

namespace
{
    struct RangeImageHandle
    {
        pcl::RangeImage image;
    };

    void* createRangeImage(const Cloud* input, double angularResolution,
        double maxAngleWidth, double maxAngleHeight, const Eigen::Affine3f& sensorPose)
    {
        const auto resolution = static_cast<float>(angularResolution);
        const auto widthAngle = static_cast<float>(maxAngleWidth);
        const auto heightAngle = static_cast<float>(maxAngleHeight);
        if (!input || !(resolution > 0) || !std::isfinite(resolution) ||
            !(maxAngleWidth > 0) || !std::isfinite(widthAngle) ||
            !(maxAngleHeight > 0) || !std::isfinite(heightAngle))
            return nullptr;

        // PCL stores image coordinates as signed ints and multiplies width by height before allocating.
        const float reciprocal = 1.0f / resolution;
        const double width = std::floor(widthAngle * reciprocal);
        const double height = std::floor(heightAngle * reciprocal);
        constexpr double maxPixels = std::numeric_limits<int>::max();
        if (!(std::floor(pcl::deg2rad(360.0f) * reciprocal) <= maxPixels &&
              width <= maxPixels && height <= maxPixels && width * height <= maxPixels))
            return nullptr;

        try
        {
            auto handle = std::make_unique<RangeImageHandle>();
            handle->image.createFromPointCloud(*view(input), resolution, widthAngle, heightAngle,
                sensorPose, pcl::RangeImage::CAMERA_FRAME, 0.0f, 0.0f, 0);
            return handle.release();
        }
        catch (...)
        {
            return nullptr;
        }
    }
}

PCL_CSHARP_EXPORT void* __stdcall rangeImageCreate(
    const Cloud* input, double angularResolution, double maxAngleWidth, double maxAngleHeight)
{
    return createRangeImage(input, angularResolution, maxAngleWidth, maxAngleHeight, Eigen::Affine3f::Identity());
}

PCL_CSHARP_EXPORT void* __stdcall rangeImageCreateFromPose(const Cloud* input, const float* sensorPose,
    double angularResolution, double maxAngleWidth, double maxAngleHeight)
{
    if (!sensorPose)
        return nullptr;
    const Eigen::Map<const Eigen::Matrix<float, 4, 4, Eigen::RowMajor>> matrix(sensorPose);
    if (!matrix.allFinite() || matrix(3, 0) != 0 || matrix(3, 1) != 0 || matrix(3, 2) != 0 || matrix(3, 3) != 1)
        return nullptr;

    constexpr double tolerance = 1e-4;
    const Eigen::Matrix3d rotation = matrix.topLeftCorner<3, 3>().cast<double>();
    if ((rotation * rotation.transpose() - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() > tolerance ||
        std::abs(rotation.determinant() - 1.0) > tolerance)
        return nullptr;

    const Eigen::Affine3f pose(matrix);
    return createRangeImage(input, angularResolution, maxAngleWidth, maxAngleHeight, pose);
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
        constexpr int floatsPerDescriptor = 6 + 36;
        if (descriptors.size() > std::numeric_limits<int>::max() / floatsPerDescriptor)
            return algorithm_failed;
        const int required = static_cast<int>(descriptors.size()) * floatsPerDescriptor;
        if (required > capacity)
            return -required;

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
    // PCL uses -infinity and +infinity for automatic lower and upper bounds.
    if (!handle || !(minValue <= maxValue) ||
        minValue == std::numeric_limits<double>::infinity() ||
        maxValue == -std::numeric_limits<double>::infinity())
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
