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

/* ---------------------------- PointXYZRGBA ---------------------------- */

PT_HEAD pcl::PointCloud<pcl::PointXYZRGBA>* PT_CALL createXyzRgba()
{
    return new pcl::PointCloud<pcl::PointXYZRGBA>();
}

PT_HEAD void PT_CALL deleteXyzRgba(pcl::PointCloud<pcl::PointXYZRGBA>* cloud)
{
    delete cloud;
}

PT_HEAD int PT_CALL countXyzRgba(pcl::PointCloud<pcl::PointXYZRGBA>* cloud)
{
    return cloud == nullptr ? 0 : static_cast<int>(cloud->size());
}

PT_HEAD void PT_CALL getXyzRgba(pcl::PointCloud<pcl::PointXYZRGBA>* cloud, int index, double* out)
{
    if (cloud == nullptr || out == nullptr || index < 0 || static_cast<std::size_t>(index) >= cloud->size())
        return;

    const auto& point = cloud->points[static_cast<std::size_t>(index)];
    out[0] = point.x;
    out[1] = point.y;
    out[2] = point.z;
    out[3] = point.r;
    out[4] = point.g;
    out[5] = point.b;
    out[6] = point.a;
}

PT_HEAD void PT_CALL setXyzRgba(
    pcl::PointCloud<pcl::PointXYZRGBA>* cloud, int index, double x, double y, double z,
    int red, int green, int blue, int alpha)
{
    if (cloud == nullptr || index < 0 || static_cast<std::size_t>(index) >= cloud->size())
        return;

    auto& point = cloud->points[static_cast<std::size_t>(index)];
    point.x = static_cast<float>(x);
    point.y = static_cast<float>(y);
    point.z = static_cast<float>(z);
    point.r = static_cast<std::uint8_t>(red);
    point.g = static_cast<std::uint8_t>(green);
    point.b = static_cast<std::uint8_t>(blue);
    point.a = static_cast<std::uint8_t>(alpha);
}

PT_HEAD void PT_CALL pushXyzRgba(
    pcl::PointCloud<pcl::PointXYZRGBA>* cloud, double x, double y, double z,
    int red, int green, int blue, int alpha)
{
    if (cloud == nullptr)
        return;

    pcl::PointXYZRGBA point;
    point.x = static_cast<float>(x);
    point.y = static_cast<float>(y);
    point.z = static_cast<float>(z);
    point.r = static_cast<std::uint8_t>(red);
    point.g = static_cast<std::uint8_t>(green);
    point.b = static_cast<std::uint8_t>(blue);
    point.a = static_cast<std::uint8_t>(alpha);
    cloud->points.push_back(point);
    refreshSize(cloud);
}

PT_HEAD void PT_CALL clearXyzRgba(pcl::PointCloud<pcl::PointXYZRGBA>* cloud)
{
    if (cloud == nullptr)
        return;
    cloud->clear();
    cloud->width = 0;
    cloud->height = 0;
}

PT_HEAD void PT_CALL resizeXyzRgba(pcl::PointCloud<pcl::PointXYZRGBA>* cloud, int size)
{
    if (cloud == nullptr || size < 0)
        return;
    cloud->points.resize(static_cast<std::size_t>(size));
    refreshSize(cloud);
}

PT_HEAD int PT_CALL loadXyzRgba(const char* path, pcl::PointCloud<pcl::PointXYZRGBA>* cloud)
{
    if (path == nullptr || cloud == nullptr)
        return -1;
    const std::string file(path);
    const int result = endsWith(file, ".ply")
        ? pcl::io::loadPLYFile<pcl::PointXYZRGBA>(file, *cloud)
        : pcl::io::loadPCDFile<pcl::PointXYZRGBA>(file, *cloud);
    return result == 0 ? 0 : -1;
}

PT_HEAD int PT_CALL saveXyzRgba(const char* path, pcl::PointCloud<pcl::PointXYZRGBA>* cloud, int binary)
{
    if (path == nullptr || cloud == nullptr)
        return -1;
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

PT_HEAD int PT_CALL convertXyzToXyzRgba(
    const pcl::PointCloud<pcl::PointXYZ>* input, pcl::PointCloud<pcl::PointXYZRGBA>* output)
{
    if (input == nullptr || output == nullptr)
        return -1;

    output->points.clear();
    output->points.reserve(input->size());
    for (const auto& point : input->points)
    {
        pcl::PointXYZRGBA converted;
        converted.x = point.x;
        converted.y = point.y;
        converted.z = point.z;
        converted.r = 255;
        converted.g = 255;
        converted.b = 255;
        converted.a = 255;
        output->points.push_back(converted);
    }
    output->width = input->width;
    output->height = input->height;
    return 0;
}

PT_HEAD int PT_CALL convertXyzRgbaToXyz(
    const pcl::PointCloud<pcl::PointXYZRGBA>* input, pcl::PointCloud<pcl::PointXYZ>* output)
{
    if (input == nullptr || output == nullptr)
        return -1;

    output->points.clear();
    output->points.reserve(input->size());
    for (const auto& point : input->points)
        output->points.emplace_back(point.x, point.y, point.z);
    output->width = input->width;
    output->height = input->height;
    return 0;
}

/* ---------------------------- Normal ---------------------------- */

PT_HEAD pcl::PointCloud<pcl::Normal>* PT_CALL createNormal()
{
    return new pcl::PointCloud<pcl::Normal>();
}

PT_HEAD void PT_CALL deleteNormal(pcl::PointCloud<pcl::Normal>* cloud)
{
    delete cloud;
}

PT_HEAD int PT_CALL countNormal(pcl::PointCloud<pcl::Normal>* cloud)
{
    return cloud == nullptr ? 0 : static_cast<int>(cloud->size());
}

PT_HEAD void PT_CALL getNormal(pcl::PointCloud<pcl::Normal>* cloud, int index, double* out)
{
    if (cloud == nullptr || out == nullptr || index < 0 || static_cast<std::size_t>(index) >= cloud->size())
        return;

    const auto& point = cloud->points[static_cast<std::size_t>(index)];
    out[0] = point.normal_x;
    out[1] = point.normal_y;
    out[2] = point.normal_z;
    out[3] = point.curvature;
}

PT_HEAD void PT_CALL setNormal(
    pcl::PointCloud<pcl::Normal>* cloud, int index,
    double normalX, double normalY, double normalZ, double curvature)
{
    if (cloud == nullptr || index < 0 || static_cast<std::size_t>(index) >= cloud->size())
        return;

    auto& point = cloud->points[static_cast<std::size_t>(index)];
    point.normal_x = static_cast<float>(normalX);
    point.normal_y = static_cast<float>(normalY);
    point.normal_z = static_cast<float>(normalZ);
    point.curvature = static_cast<float>(curvature);
}

PT_HEAD void PT_CALL pushNormal(
    pcl::PointCloud<pcl::Normal>* cloud,
    double normalX, double normalY, double normalZ, double curvature)
{
    if (cloud == nullptr)
        return;

    pcl::Normal point;
    point.normal_x = static_cast<float>(normalX);
    point.normal_y = static_cast<float>(normalY);
    point.normal_z = static_cast<float>(normalZ);
    point.curvature = static_cast<float>(curvature);
    cloud->points.push_back(point);
    refreshSize(cloud);
}

PT_HEAD void PT_CALL clearNormal(pcl::PointCloud<pcl::Normal>* cloud)
{
    if (cloud == nullptr)
        return;
    cloud->clear();
    cloud->width = 0;
    cloud->height = 0;
}

PT_HEAD void PT_CALL resizeNormal(pcl::PointCloud<pcl::Normal>* cloud, int size)
{
    if (cloud == nullptr || size < 0)
        return;
    cloud->points.resize(static_cast<std::size_t>(size));
    refreshSize(cloud);
}

PT_HEAD int PT_CALL importNormals(
    pcl::PointCloud<pcl::Normal>* cloud, const float* values, int count)
{
    if (cloud == nullptr || count < 0 || (count > 0 && values == nullptr))
        return -1;

    cloud->points.resize(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i)
    {
        auto& point = cloud->points[static_cast<std::size_t>(i)];
        point.normal_x = values[i * 4];
        point.normal_y = values[i * 4 + 1];
        point.normal_z = values[i * 4 + 2];
        point.curvature = values[i * 4 + 3];
    }
    refreshSize(cloud);
    return 0;
}

PT_HEAD int PT_CALL exportNormals(
    pcl::PointCloud<pcl::Normal>* cloud, float* values, int capacity)
{
    if (cloud == nullptr || values == nullptr || capacity < 0 ||
        static_cast<std::size_t>(capacity) < cloud->size())
        return -1;

    for (std::size_t i = 0; i < cloud->size(); ++i)
    {
        const auto& point = cloud->points[i];
        values[i * 4] = point.normal_x;
        values[i * 4 + 1] = point.normal_y;
        values[i * 4 + 2] = point.normal_z;
        values[i * 4 + 3] = point.curvature;
    }
    return static_cast<int>(cloud->size());
}

PT_HEAD int PT_CALL loadNormal(const char* path, pcl::PointCloud<pcl::Normal>* cloud)
{
    if (path == nullptr || cloud == nullptr)
        return -1;
    const std::string file(path);
    const int result = endsWith(file, ".ply")
        ? pcl::io::loadPLYFile<pcl::Normal>(file, *cloud)
        : pcl::io::loadPCDFile<pcl::Normal>(file, *cloud);
    return result == 0 ? 0 : -1;
}

PT_HEAD int PT_CALL saveNormal(const char* path, pcl::PointCloud<pcl::Normal>* cloud, int binary)
{
    if (path == nullptr || cloud == nullptr)
        return -1;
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

/* ---------------------------- PointNormal ---------------------------- */

PT_HEAD pcl::PointCloud<pcl::PointNormal>* PT_CALL createPointNormal()
{
    return new pcl::PointCloud<pcl::PointNormal>();
}

PT_HEAD void PT_CALL deletePointNormal(pcl::PointCloud<pcl::PointNormal>* cloud)
{
    delete cloud;
}

PT_HEAD int PT_CALL countPointNormal(pcl::PointCloud<pcl::PointNormal>* cloud)
{
    return cloud == nullptr ? 0 : static_cast<int>(cloud->size());
}

PT_HEAD void PT_CALL getPointNormal(pcl::PointCloud<pcl::PointNormal>* cloud, int index, double* out)
{
    if (cloud == nullptr || out == nullptr || index < 0 || static_cast<std::size_t>(index) >= cloud->size())
        return;

    const auto& point = cloud->points[static_cast<std::size_t>(index)];
    out[0] = point.x;
    out[1] = point.y;
    out[2] = point.z;
    out[3] = point.normal_x;
    out[4] = point.normal_y;
    out[5] = point.normal_z;
    out[6] = point.curvature;
}

PT_HEAD void PT_CALL setPointNormal(
    pcl::PointCloud<pcl::PointNormal>* cloud, int index,
    double x, double y, double z,
    double normalX, double normalY, double normalZ, double curvature)
{
    if (cloud == nullptr || index < 0 || static_cast<std::size_t>(index) >= cloud->size())
        return;

    auto& point = cloud->points[static_cast<std::size_t>(index)];
    point.x = static_cast<float>(x);
    point.y = static_cast<float>(y);
    point.z = static_cast<float>(z);
    point.normal_x = static_cast<float>(normalX);
    point.normal_y = static_cast<float>(normalY);
    point.normal_z = static_cast<float>(normalZ);
    point.curvature = static_cast<float>(curvature);
}

PT_HEAD void PT_CALL pushPointNormal(
    pcl::PointCloud<pcl::PointNormal>* cloud,
    double x, double y, double z,
    double normalX, double normalY, double normalZ, double curvature)
{
    if (cloud == nullptr)
        return;

    pcl::PointNormal point;
    point.x = static_cast<float>(x);
    point.y = static_cast<float>(y);
    point.z = static_cast<float>(z);
    point.normal_x = static_cast<float>(normalX);
    point.normal_y = static_cast<float>(normalY);
    point.normal_z = static_cast<float>(normalZ);
    point.curvature = static_cast<float>(curvature);
    cloud->points.push_back(point);
    refreshSize(cloud);
}

PT_HEAD void PT_CALL clearPointNormal(pcl::PointCloud<pcl::PointNormal>* cloud)
{
    if (cloud == nullptr)
        return;
    cloud->clear();
    cloud->width = 0;
    cloud->height = 0;
}

PT_HEAD void PT_CALL resizePointNormal(pcl::PointCloud<pcl::PointNormal>* cloud, int size)
{
    if (cloud == nullptr || size < 0)
        return;
    cloud->points.resize(static_cast<std::size_t>(size));
    refreshSize(cloud);
}

PT_HEAD int PT_CALL convertXyzAndNormalToPointNormal(
    const pcl::PointCloud<pcl::PointXYZ>* xyz,
    const pcl::PointCloud<pcl::Normal>* normals,
    pcl::PointCloud<pcl::PointNormal>* output)
{
    if (xyz == nullptr || normals == nullptr || output == nullptr || xyz->size() != normals->size())
        return -1;

    output->points.resize(xyz->size());
    for (std::size_t i = 0; i < xyz->size(); ++i)
    {
        auto& point = output->points[i];
        const auto& source = xyz->points[i];
        const auto& normal = normals->points[i];
        point.x = source.x;
        point.y = source.y;
        point.z = source.z;
        point.normal_x = normal.normal_x;
        point.normal_y = normal.normal_y;
        point.normal_z = normal.normal_z;
        point.curvature = normal.curvature;
    }
    output->width = xyz->width;
    output->height = xyz->height;
    return 0;
}

PT_HEAD int PT_CALL convertPointNormalToXyz(
    const pcl::PointCloud<pcl::PointNormal>* input, pcl::PointCloud<pcl::PointXYZ>* output)
{
    if (input == nullptr || output == nullptr)
        return -1;

    output->points.resize(input->size());
    for (std::size_t i = 0; i < input->size(); ++i)
    {
        const auto& source = input->points[i];
        output->points[i] = pcl::PointXYZ(source.x, source.y, source.z);
    }
    output->width = input->width;
    output->height = input->height;
    return 0;
}

PT_HEAD int PT_CALL convertPointNormalToNormal(
    const pcl::PointCloud<pcl::PointNormal>* input, pcl::PointCloud<pcl::Normal>* output)
{
    if (input == nullptr || output == nullptr)
        return -1;

    output->points.resize(input->size());
    for (std::size_t i = 0; i < input->size(); ++i)
    {
        auto& point = output->points[i];
        const auto& source = input->points[i];
        point.normal_x = source.normal_x;
        point.normal_y = source.normal_y;
        point.normal_z = source.normal_z;
        point.curvature = source.curvature;
    }
    output->width = input->width;
    output->height = input->height;
    return 0;
}

PT_HEAD int PT_CALL loadPointNormal(const char* path, pcl::PointCloud<pcl::PointNormal>* cloud)
{
    if (path == nullptr || cloud == nullptr)
        return -1;
    const std::string file(path);
    const int result = endsWith(file, ".ply")
        ? pcl::io::loadPLYFile<pcl::PointNormal>(file, *cloud)
        : pcl::io::loadPCDFile<pcl::PointNormal>(file, *cloud);
    return result == 0 ? 0 : -1;
}

PT_HEAD int PT_CALL savePointNormal(const char* path, pcl::PointCloud<pcl::PointNormal>* cloud, int binary)
{
    if (path == nullptr || cloud == nullptr)
        return -1;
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

/* ---------------------------- Field-preserving concatenation ---------------------------- */

namespace
{
    template <typename CloudT>
    int concatenateTyped(const CloudT* first, const CloudT* second, CloudT* output)
    {
        if (first == nullptr || second == nullptr || output == nullptr)
            return -1;

        output->points.clear();
        output->points.reserve(first->size() + second->size());
        output->points.insert(output->points.end(), first->points.begin(), first->points.end());
        output->points.insert(output->points.end(), second->points.begin(), second->points.end());
        output->width = static_cast<std::uint32_t>(output->size());
        output->height = output->empty() ? 0 : 1;
        output->is_dense = first->is_dense && second->is_dense;
        return 0;
    }
}

PT_HEAD int PT_CALL concatenateXyzI(
    const pcl::PointCloud<pcl::PointXYZI>* first,
    const pcl::PointCloud<pcl::PointXYZI>* second,
    pcl::PointCloud<pcl::PointXYZI>* output)
{
    return concatenateTyped(first, second, output);
}

PT_HEAD int PT_CALL concatenateXyzRgb(
    const pcl::PointCloud<pcl::PointXYZRGB>* first,
    const pcl::PointCloud<pcl::PointXYZRGB>* second,
    pcl::PointCloud<pcl::PointXYZRGB>* output)
{
    return concatenateTyped(first, second, output);
}

PT_HEAD int PT_CALL concatenateXyzRgba(
    const pcl::PointCloud<pcl::PointXYZRGBA>* first,
    const pcl::PointCloud<pcl::PointXYZRGBA>* second,
    pcl::PointCloud<pcl::PointXYZRGBA>* output)
{
    return concatenateTyped(first, second, output);
}

PT_HEAD int PT_CALL concatenateNormal(
    const pcl::PointCloud<pcl::Normal>* first,
    const pcl::PointCloud<pcl::Normal>* second,
    pcl::PointCloud<pcl::Normal>* output)
{
    return concatenateTyped(first, second, output);
}

PT_HEAD int PT_CALL concatenatePointNormal(
    const pcl::PointCloud<pcl::PointNormal>* first,
    const pcl::PointCloud<pcl::PointNormal>* second,
    pcl::PointCloud<pcl::PointNormal>* output)
{
    return concatenateTyped(first, second, output);
}

/* ---------------------------- PointWithRange ---------------------------- */

PT_HEAD pcl::PointCloud<pcl::PointWithRange>* PT_CALL createPointWithRange()
{
    return new pcl::PointCloud<pcl::PointWithRange>();
}

PT_HEAD void PT_CALL deletePointWithRange(pcl::PointCloud<pcl::PointWithRange>* cloud)
{
    delete cloud;
}

PT_HEAD int PT_CALL countPointWithRange(pcl::PointCloud<pcl::PointWithRange>* cloud)
{
    return cloud == nullptr ? 0 : static_cast<int>(cloud->size());
}

PT_HEAD void PT_CALL getPointWithRange(
    pcl::PointCloud<pcl::PointWithRange>* cloud, int index, double* out)
{
    if (cloud == nullptr || out == nullptr || index < 0 || static_cast<std::size_t>(index) >= cloud->size())
        return;

    const auto& point = cloud->points[static_cast<std::size_t>(index)];
    out[0] = point.x;
    out[1] = point.y;
    out[2] = point.z;
    out[3] = point.range;
}

PT_HEAD void PT_CALL setPointWithRange(
    pcl::PointCloud<pcl::PointWithRange>* cloud, int index,
    double x, double y, double z, double range)
{
    if (cloud == nullptr || index < 0 || static_cast<std::size_t>(index) >= cloud->size())
        return;

    auto& point = cloud->points[static_cast<std::size_t>(index)];
    point.x = static_cast<float>(x);
    point.y = static_cast<float>(y);
    point.z = static_cast<float>(z);
    point.range = static_cast<float>(range);
}

PT_HEAD void PT_CALL pushPointWithRange(
    pcl::PointCloud<pcl::PointWithRange>* cloud, double x, double y, double z, double range)
{
    if (cloud == nullptr)
        return;

    pcl::PointWithRange point(
        static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), static_cast<float>(range));
    cloud->points.push_back(point);
    refreshSize(cloud);
}

PT_HEAD void PT_CALL clearPointWithRange(pcl::PointCloud<pcl::PointWithRange>* cloud)
{
    if (cloud == nullptr)
        return;
    cloud->clear();
    cloud->width = 0;
    cloud->height = 0;
}

PT_HEAD void PT_CALL resizePointWithRange(pcl::PointCloud<pcl::PointWithRange>* cloud, int size)
{
    if (cloud == nullptr || size < 0)
        return;
    cloud->points.resize(static_cast<std::size_t>(size));
    refreshSize(cloud);
}

/* ---------------------------- PointWithRange IO ---------------------------- */

PT_HEAD int PT_CALL loadPointWithRange(const char* path, pcl::PointCloud<pcl::PointWithRange>* cloud)
{
    if (path == nullptr || cloud == nullptr)
        return -1;
    const std::string file(path);
    const int result = endsWith(file, ".ply")
        ? pcl::io::loadPLYFile<pcl::PointWithRange>(file, *cloud)
        : pcl::io::loadPCDFile<pcl::PointWithRange>(file, *cloud);
    return result == 0 ? 0 : -1;
}

PT_HEAD int PT_CALL savePointWithRange(const char* path, pcl::PointCloud<pcl::PointWithRange>* cloud, int binary)
{
    if (path == nullptr || cloud == nullptr)
        return -1;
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
