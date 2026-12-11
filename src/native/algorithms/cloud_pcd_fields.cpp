#include "pcl_csharp/cloud_api.h"

#include <pcl/PCLPointCloud2.h>
#include <pcl/PCLPointField.h>
#include <pcl/io/pcd_io.h>

#include <climits>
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
