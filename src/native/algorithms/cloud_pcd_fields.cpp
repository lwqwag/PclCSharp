#include "pcl_csharp/cloud_api.h"

#include <pcl/PCLPointCloud2.h>
#include <pcl/PCLPointField.h>
#include <pcl/io/pcd_io.h>

#include <Eigen/Geometry>

#include <climits>
#include <cstdint>
#include <vector>
#include <cstring>
#include <string>

namespace
{
    struct PcdFieldsHandle
    {
        pcl::PCLPointCloud2 cloud;
    };

    int datatypeSize(std::uint8_t datatype)
    {
        switch (datatype)
        {
            case pcl::PCLPointField::INT8:
            case pcl::PCLPointField::UINT8:
                return 1;
            case pcl::PCLPointField::INT16:
            case pcl::PCLPointField::UINT16:
                return 2;
            case pcl::PCLPointField::INT32:
            case pcl::PCLPointField::UINT32:
            case pcl::PCLPointField::FLOAT32:
                return 4;
            case pcl::PCLPointField::FLOAT64:
                return 8;
            default:
                return 0;
        }
    }
}

PCL_CSHARP_EXPORT void* __stdcall pcdFieldsLoad(const char* path)
{
    if (!path)
        return nullptr;

    try
    {
        pcl::PCDReader reader;
        pcl::PCLPointCloud2 cloud;
        if (reader.read(path, cloud) < 0)
            return nullptr;

        auto* handle = new PcdFieldsHandle;
        handle->cloud = std::move(cloud);
        return handle;
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void __stdcall pcdFieldsDestroy(void* handle)
{
    delete static_cast<PcdFieldsHandle*>(handle);
}

PCL_CSHARP_EXPORT int __stdcall pcdFieldsPointCount(void* handle)
{
    auto* fields = static_cast<PcdFieldsHandle*>(handle);
    if (!fields)
        return -1;
    const std::size_t count = static_cast<std::size_t>(fields->cloud.width) * fields->cloud.height;
    if (count == 0 && fields->cloud.point_step > 0)
        return static_cast<int>(fields->cloud.data.size() / fields->cloud.point_step);
    return static_cast<int>(count);
}

PCL_CSHARP_EXPORT int __stdcall pcdFieldsFieldCount(void* handle)
{
    auto* fields = static_cast<PcdFieldsHandle*>(handle);
    return fields ? static_cast<int>(fields->cloud.fields.size()) : -1;
}

PCL_CSHARP_EXPORT int __stdcall pcdFieldsFieldInfo(
    void* handle, int index, char* name, int nameCapacity, int* offset, int* datatype, int* count)
{
    auto* fields = static_cast<PcdFieldsHandle*>(handle);
    if (!fields || !name || nameCapacity <= 0 || !offset || !datatype || !count ||
        index < 0 || static_cast<std::size_t>(index) >= fields->cloud.fields.size())
        return -1;

    const auto& field = fields->cloud.fields[static_cast<std::size_t>(index)];
    std::strncpy(name, field.name.c_str(), static_cast<std::size_t>(nameCapacity - 1));
    name[nameCapacity - 1] = '\0';
    *offset = static_cast<int>(field.offset);
    *datatype = static_cast<int>(field.datatype);
    *count = static_cast<int>(field.count);
    return 0;
}

PCL_CSHARP_EXPORT int __stdcall pcdFieldsCopyField(
    void* handle, const char* name, unsigned char* buffer, int bufferSize)
{
    auto* fields = static_cast<PcdFieldsHandle*>(handle);
    if (!fields || !name || bufferSize < 0)
        return -1;

    const pcl::PCLPointField* field = nullptr;
    for (const auto& candidate : fields->cloud.fields)
    {
        if (candidate.name == name)
        {
            field = &candidate;
            break;
        }
    }
    if (!field)
        return -1;

    const int elementSize = datatypeSize(field->datatype);
    if (elementSize <= 0)
        return -1;

    const int pointCount = pcdFieldsPointCount(handle);
    const std::size_t bytesPerPoint = static_cast<std::size_t>(elementSize) * field->count;
    const std::size_t total = bytesPerPoint * static_cast<std::size_t>(pointCount < 0 ? 0 : pointCount);
    if (total > static_cast<std::size_t>(INT_MAX))
        return -1;
    if (!buffer || static_cast<std::size_t>(bufferSize) < total)
        return -static_cast<int>(total);

    for (int point = 0; point < pointCount; ++point)
    {
        const std::size_t sourceOffset =
            static_cast<std::size_t>(point) * fields->cloud.point_step + field->offset;
        std::memcpy(
            buffer + static_cast<std::size_t>(point) * bytesPerPoint,
            fields->cloud.data.data() + sourceOffset,
            bytesPerPoint);
    }

    return static_cast<int>(total);
}

namespace
{
    int fieldPointCount(const pcl::PCLPointCloud2& cloud)
    {
        const std::size_t count = static_cast<std::size_t>(cloud.width) * cloud.height;
        if (count == 0 && cloud.point_step > 0)
            return static_cast<int>(cloud.data.size() / cloud.point_step);
        return static_cast<int>(count);
    }

    void normalizeLayout(pcl::PCLPointCloud2& cloud)
    {
        const int points = fieldPointCount(cloud);
        if (points <= 0)
            return;
        if (cloud.width == 0 || static_cast<std::size_t>(cloud.width) * cloud.height != static_cast<std::size_t>(points))
        {
            cloud.width = static_cast<std::uint32_t>(points);
            cloud.height = 1;
        }
        cloud.row_step = cloud.point_step * cloud.width;
    }

    int findFieldIndex(const pcl::PCLPointCloud2& cloud, const char* name)
    {
        for (std::size_t i = 0; i < cloud.fields.size(); ++i)
        {
            if (cloud.fields[i].name == name)
                return static_cast<int>(i);
        }
        return -1;
    }

    int removeFieldAt(pcl::PCLPointCloud2& cloud, int index)
    {
        if (index < 0 || static_cast<std::size_t>(index) >= cloud.fields.size())
            return -1;

        const auto& field = cloud.fields[static_cast<std::size_t>(index)];
        const int elementSize = datatypeSize(field.datatype);
        if (elementSize <= 0 || field.count == 0)
            return -1;

        const std::size_t fieldBytes = static_cast<std::size_t>(elementSize) * field.count;
        if (fieldBytes > cloud.point_step || field.offset + fieldBytes > cloud.point_step)
            return -1;

        const int points = fieldPointCount(cloud);
        const std::size_t oldStep = cloud.point_step;
        const std::size_t newStep = oldStep - fieldBytes;
        const std::size_t expected = static_cast<std::size_t>(points) * oldStep;
        if (expected > cloud.data.size())
            return -1;

        std::vector<unsigned char> data(static_cast<std::size_t>(points) * newStep);
        const std::size_t prefix = field.offset;
        const std::size_t suffix = oldStep - field.offset - fieldBytes;
        for (int point = 0; point < points; ++point)
        {
            const unsigned char* source = cloud.data.data() + static_cast<std::size_t>(point) * oldStep;
            unsigned char* destination = data.data() + static_cast<std::size_t>(point) * newStep;
            if (prefix > 0)
                std::memcpy(destination, source, prefix);
            if (suffix > 0)
                std::memcpy(destination + prefix, source + prefix + fieldBytes, suffix);
        }

        cloud.data = std::move(data);
        cloud.point_step = static_cast<std::uint32_t>(newStep);
        cloud.fields.erase(cloud.fields.begin() + index);
        for (std::size_t i = static_cast<std::size_t>(index); i < cloud.fields.size(); ++i)
            cloud.fields[i].offset = static_cast<std::uint32_t>(cloud.fields[i].offset - fieldBytes);
        normalizeLayout(cloud);
        return 0;
    }

    int addField(
        pcl::PCLPointCloud2& cloud, const char* name, int datatype, int count, const unsigned char* values)
    {
        const int elementSize = datatypeSize(static_cast<std::uint8_t>(datatype));
        if (elementSize <= 0 || count <= 0 || !name || name[0] == '\0')
            return -1;

        const int points = fieldPointCount(cloud);
        const std::size_t bytesPerPoint = static_cast<std::size_t>(elementSize) * count;
        const std::size_t oldStep = cloud.point_step;
        const std::size_t newStep = oldStep + bytesPerPoint;
        const std::size_t expected = static_cast<std::size_t>(points) * oldStep;
        if (expected > cloud.data.size())
            return -1;

        std::vector<unsigned char> data(static_cast<std::size_t>(points) * newStep);
        for (int point = 0; point < points; ++point)
        {
            const std::size_t sourceOffset = static_cast<std::size_t>(point) * oldStep;
            const std::size_t destinationOffset = static_cast<std::size_t>(point) * newStep;
            if (oldStep > 0)
                std::memcpy(data.data() + destinationOffset, cloud.data.data() + sourceOffset, oldStep);
            if (bytesPerPoint > 0)
            {
                std::memcpy(
                    data.data() + destinationOffset + oldStep,
                    values + static_cast<std::size_t>(point) * bytesPerPoint,
                    bytesPerPoint);
            }
        }

        cloud.data = std::move(data);
        cloud.point_step = static_cast<std::uint32_t>(newStep);
        pcl::PCLPointField field;
        field.name = name;
        field.offset = static_cast<std::uint32_t>(oldStep);
        field.datatype = static_cast<std::uint8_t>(datatype);
        field.count = static_cast<std::uint32_t>(count);
        cloud.fields.push_back(field);
        normalizeLayout(cloud);
        return 0;
    }
}

PCL_CSHARP_EXPORT int __stdcall pcdFieldsSave(void* handle, const char* path, int binary)
{
    auto* fields = static_cast<PcdFieldsHandle*>(handle);
    if (!fields || !path)
        return pcl_csharp::invalid_argument;

    try
    {
        normalizeLayout(fields->cloud);
        pcl::PCDWriter writer;
        const int result = writer.write(
            path, fields->cloud, Eigen::Vector4f::Zero(), Eigen::Quaternionf::Identity(), binary != 0);
        return result == 0 ? 0 : pcl_csharp::algorithm_failed;
    }
    catch (...)
    {
        return pcl_csharp::algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall pcdFieldsSetField(
    void* handle, const char* name, const unsigned char* data, int dataSize, int datatype, int count)
{
    auto* fields = static_cast<PcdFieldsHandle*>(handle);
    if (!fields || !name || name[0] == '\0' || datatype <= 0 || count <= 0 || dataSize < 0)
        return pcl_csharp::invalid_argument;

    const int elementSize = datatypeSize(static_cast<std::uint8_t>(datatype));
    if (elementSize <= 0)
        return pcl_csharp::invalid_argument;

    normalizeLayout(fields->cloud);
    const int points = fieldPointCount(fields->cloud);
    const std::size_t bytesPerPoint = static_cast<std::size_t>(elementSize) * count;
    const std::size_t expected = bytesPerPoint * static_cast<std::size_t>(points);
    if (expected > static_cast<std::size_t>(INT_MAX) ||
        static_cast<std::size_t>(dataSize) != expected ||
        (expected > 0 && data == nullptr))
        return pcl_csharp::invalid_argument;

    try
    {
        const int existing = findFieldIndex(fields->cloud, name);
        if (existing >= 0)
        {
            const auto& old = fields->cloud.fields[static_cast<std::size_t>(existing)];
            const int oldElementSize = datatypeSize(old.datatype);
            const std::size_t oldBytes = static_cast<std::size_t>(oldElementSize) * old.count;
            if (oldBytes == bytesPerPoint)
            {
                for (int point = 0; point < points; ++point)
                {
                    const std::size_t offset =
                        static_cast<std::size_t>(point) * fields->cloud.point_step + old.offset;
                    std::memcpy(
                        fields->cloud.data.data() + offset,
                        data + static_cast<std::size_t>(point) * bytesPerPoint,
                        bytesPerPoint);
                }
                fields->cloud.fields[static_cast<std::size_t>(existing)].datatype =
                    static_cast<std::uint8_t>(datatype);
                fields->cloud.fields[static_cast<std::size_t>(existing)].count =
                    static_cast<std::uint32_t>(count);
                return 0;
            }
            if (removeFieldAt(fields->cloud, existing) != 0)
                return pcl_csharp::algorithm_failed;
        }

        return addField(fields->cloud, name, datatype, count, data) == 0
            ? 0
            : pcl_csharp::algorithm_failed;
    }
    catch (...)
    {
        return pcl_csharp::algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall pcdFieldsRemoveField(void* handle, const char* name)
{
    auto* fields = static_cast<PcdFieldsHandle*>(handle);
    if (!fields || !name)
        return pcl_csharp::invalid_argument;

    try
    {
        const int index = findFieldIndex(fields->cloud, name);
        if (index < 0)
            return pcl_csharp::invalid_argument;
        return removeFieldAt(fields->cloud, index) == 0 ? 0 : pcl_csharp::algorithm_failed;
    }
    catch (...)
    {
        return pcl_csharp::algorithm_failed;
    }
}
