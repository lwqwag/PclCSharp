#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>

#include <cstdint>
#include <string>

#define PT_EXTERNC extern "C"
#define PT_HEAD PT_EXTERNC __declspec(dllexport)
#define PT_CALL __stdcall

namespace
{
    bool endsWith(const std::string& value, const char* suffix)
    {
        const std::string tail(suffix);
        return value.size() >= tail.size() &&
               value.compare(value.size() - tail.size(), tail.size(), tail) == 0;
    }

    template <typename CloudT>
    void refreshSize(CloudT* cloud)
    {
        cloud->width = static_cast<std::uint32_t>(cloud->size());
        cloud->height = cloud->empty() ? 0 : 1;
    }
}

/* ---------------------------- PointXYZI ---------------------------- */

PT_HEAD pcl::PointCloud<pcl::PointXYZI>* PT_CALL createXyzI()
{
    return new pcl::PointCloud<pcl::PointXYZI>();
}

PT_HEAD void PT_CALL deleteXyzI(pcl::PointCloud<pcl::PointXYZI>* cloud)
{
    delete cloud;
}

PT_HEAD int PT_CALL countXyzI(pcl::PointCloud<pcl::PointXYZI>* cloud)
{
    return cloud == nullptr ? 0 : static_cast<int>(cloud->size());
}

PT_HEAD void PT_CALL getXyzI(pcl::PointCloud<pcl::PointXYZI>* cloud, int index, double* out)
{
    if (cloud == nullptr || out == nullptr || index < 0 || static_cast<std::size_t>(index) >= cloud->size())
    {
        return;
    }
    const auto& point = cloud->points[static_cast<std::size_t>(index)];
    out[0] = point.x;
    out[1] = point.y;
    out[2] = point.z;
    out[3] = point.intensity;
}

PT_HEAD void PT_CALL setXyzI(
    pcl::PointCloud<pcl::PointXYZI>* cloud, int index, double x, double y, double z, double intensity)
{
    if (cloud == nullptr || index < 0 || static_cast<std::size_t>(index) >= cloud->size())
    {
        return;
    }
    auto& point = cloud->points[static_cast<std::size_t>(index)];
    point.x = static_cast<float>(x);
    point.y = static_cast<float>(y);
    point.z = static_cast<float>(z);
    point.intensity = static_cast<float>(intensity);
}

PT_HEAD void PT_CALL pushXyzI(
    pcl::PointCloud<pcl::PointXYZI>* cloud, double x, double y, double z, double intensity)
{
    if (cloud == nullptr)
    {
        return;
    }
    cloud->points.emplace_back(
        static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), static_cast<float>(intensity));
    refreshSize(cloud);
}

PT_HEAD void PT_CALL clearXyzI(pcl::PointCloud<pcl::PointXYZI>* cloud)
{
    if (cloud == nullptr)
    {
        return;
    }
    cloud->clear();
    cloud->width = 0;
    cloud->height = 0;
}

PT_HEAD void PT_CALL resizeXyzI(pcl::PointCloud<pcl::PointXYZI>* cloud, int size)
{
    if (cloud == nullptr || size < 0)
    {
        return;
    }
    cloud->points.resize(static_cast<std::size_t>(size));
    refreshSize(cloud);
}

PT_HEAD int PT_CALL loadXyzI(const char* path, pcl::PointCloud<pcl::PointXYZI>* cloud)
{
    if (path == nullptr || cloud == nullptr)
    {
        return -1;
    }
    const std::string file(path);
    const int result = endsWith(file, ".ply")
        ? pcl::io::loadPLYFile<pcl::PointXYZI>(file, *cloud)
        : pcl::io::loadPCDFile<pcl::PointXYZI>(file, *cloud);
    return result == 0 ? 0 : -1;
}

PT_HEAD int PT_CALL saveXyzI(const char* path, pcl::PointCloud<pcl::PointXYZI>* cloud, int binary)
{
    if (path == nullptr || cloud == nullptr)
    {
        return -1;
    }
    const std::string file(path);
    if (endsWith(file, ".ply"))
    {
        const int result = binary != 0
            ? pcl::io::savePLYFileBinary(file, *cloud)
            : pcl::io::savePLYFileASCII(file, *cloud);
        return result == 0 ? 0 : -1;
    }
    return pcl::io::savePCDFile(file, *cloud, binary != 0) == 0 ? 0 : -1;
}

PT_HEAD int PT_CALL convertXyzToXyzI(
    const pcl::PointCloud<pcl::PointXYZ>* input, pcl::PointCloud<pcl::PointXYZI>* output)
{
    if (input == nullptr || output == nullptr)
    {
        return -1;
    }
    output->points.clear();
    output->points.reserve(input->size());
    for (const auto& point : input->points)
        output->points.emplace_back(point.x, point.y, point.z, 0.0f);
    output->width = input->width;
    output->height = input->height;
    return 0;
}

PT_HEAD int PT_CALL convertXyzIToXyz(
    const pcl::PointCloud<pcl::PointXYZI>* input, pcl::PointCloud<pcl::PointXYZ>* output)
{
    if (input == nullptr || output == nullptr)
    {
        return -1;
    }
    output->points.clear();
    output->points.reserve(input->size());
    for (const auto& point : input->points)
        output->points.emplace_back(point.x, point.y, point.z);
    output->width = input->width;
    output->height = input->height;
    return 0;
}

/* ---------------------------- PointXYZRGB ---------------------------- */

PT_HEAD pcl::PointCloud<pcl::PointXYZRGB>* PT_CALL createXyzRgb()
{
    return new pcl::PointCloud<pcl::PointXYZRGB>();
}

PT_HEAD void PT_CALL deleteXyzRgb(pcl::PointCloud<pcl::PointXYZRGB>* cloud)
{
    delete cloud;
}

PT_HEAD int PT_CALL countXyzRgb(pcl::PointCloud<pcl::PointXYZRGB>* cloud)
{
    return cloud == nullptr ? 0 : static_cast<int>(cloud->size());
}

PT_HEAD void PT_CALL getXyzRgb(pcl::PointCloud<pcl::PointXYZRGB>* cloud, int index, double* out)
{
    if (cloud == nullptr || out == nullptr || index < 0 || static_cast<std::size_t>(index) >= cloud->size())
    {
        return;
    }
    const auto& point = cloud->points[static_cast<std::size_t>(index)];
    out[0] = point.x;
    out[1] = point.y;
    out[2] = point.z;
    out[3] = point.r;
    out[4] = point.g;
    out[5] = point.b;
}

PT_HEAD void PT_CALL setXyzRgb(
    pcl::PointCloud<pcl::PointXYZRGB>* cloud, int index, double x, double y, double z,
    int red, int green, int blue)
{
    if (cloud == nullptr || index < 0 || static_cast<std::size_t>(index) >= cloud->size())
    {
        return;
    }
    auto& point = cloud->points[static_cast<std::size_t>(index)];
    point.x = static_cast<float>(x);
    point.y = static_cast<float>(y);
    point.z = static_cast<float>(z);
    point.r = static_cast<std::uint8_t>(red);
    point.g = static_cast<std::uint8_t>(green);
    point.b = static_cast<std::uint8_t>(blue);
}

PT_HEAD void PT_CALL pushXyzRgb(
    pcl::PointCloud<pcl::PointXYZRGB>* cloud, double x, double y, double z, int red, int green, int blue)
{
    if (cloud == nullptr)
    {
        return;
    }
    pcl::PointXYZRGB point(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
    point.r = static_cast<std::uint8_t>(red);
    point.g = static_cast<std::uint8_t>(green);
    point.b = static_cast<std::uint8_t>(blue);
    cloud->points.push_back(point);
    refreshSize(cloud);
}

PT_HEAD void PT_CALL clearXyzRgb(pcl::PointCloud<pcl::PointXYZRGB>* cloud)
{
    if (cloud == nullptr)
    {
        return;
    }
    cloud->clear();
    cloud->width = 0;
    cloud->height = 0;
}

PT_HEAD void PT_CALL resizeXyzRgb(pcl::PointCloud<pcl::PointXYZRGB>* cloud, int size)
{
    if (cloud == nullptr || size < 0)
    {
        return;
    }
    cloud->points.resize(static_cast<std::size_t>(size));
    refreshSize(cloud);
}

PT_HEAD int PT_CALL loadXyzRgb(const char* path, pcl::PointCloud<pcl::PointXYZRGB>* cloud)
{
    if (path == nullptr || cloud == nullptr)
    {
        return -1;
    }
    const std::string file(path);
    const int result = endsWith(file, ".ply")
        ? pcl::io::loadPLYFile<pcl::PointXYZRGB>(file, *cloud)
        : pcl::io::loadPCDFile<pcl::PointXYZRGB>(file, *cloud);
    return result == 0 ? 0 : -1;
}

PT_HEAD int PT_CALL saveXyzRgb(const char* path, pcl::PointCloud<pcl::PointXYZRGB>* cloud, int binary)
{
    if (path == nullptr || cloud == nullptr)
    {
        return -1;
    }
    const std::string file(path);
    if (endsWith(file, ".ply"))
    {
        const int result = binary != 0
            ? pcl::io::savePLYFileBinary(file, *cloud)
            : pcl::io::savePLYFileASCII(file, *cloud);
        return result == 0 ? 0 : -1;
    }
    return pcl::io::savePCDFile(file, *cloud, binary != 0) == 0 ? 0 : -1;
}

PT_HEAD int PT_CALL convertXyzToXyzRgb(
    const pcl::PointCloud<pcl::PointXYZ>* input, pcl::PointCloud<pcl::PointXYZRGB>* output)
{
    if (input == nullptr || output == nullptr)
    {
        return -1;
    }
    output->points.clear();
    output->points.reserve(input->size());
    for (const auto& point : input->points)
    {
        pcl::PointXYZRGB converted(point.x, point.y, point.z);
        converted.r = 255;
        converted.g = 255;
        converted.b = 255;
        output->points.push_back(converted);
    }
    output->width = input->width;
    output->height = input->height;
    return 0;
}

PT_HEAD int PT_CALL convertXyzRgbToXyz(
    const pcl::PointCloud<pcl::PointXYZRGB>* input, pcl::PointCloud<pcl::PointXYZ>* output)
{
    if (input == nullptr || output == nullptr)
    {
        return -1;
    }
    output->points.clear();
    output->points.reserve(input->size());
    for (const auto& point : input->points)
        output->points.emplace_back(point.x, point.y, point.z);
    output->width = input->width;
    output->height = input->height;
    return 0;
}
