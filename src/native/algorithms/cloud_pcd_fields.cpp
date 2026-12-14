#include "pcl_csharp/cloud_api.h"

#include <pcl/PCLPointCloud2.h>
#include <pcl/PCLPointField.h>
#include <pcl/io/pcd_io.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <climits>
#include <cmath>
#include <memory>
#include <cstdint>
#include <vector>
#include <cstring>
#include <string>

namespace
{
    struct PcdFieldsHandle
    {
        pcl::PCLPointCloud2 cloud;
        Eigen::Vector4f origin = Eigen::Vector4f::Zero();
        Eigen::Quaternionf orientation = Eigen::Quaternionf::Identity();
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
        auto handle = std::make_unique<PcdFieldsHandle>();
        int version = 0;
        if (reader.read(path, handle->cloud, handle->origin, handle->orientation, version) < 0)
            return nullptr;
        return handle.release();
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

    // PCD records are tightly packed. Reject unexpected layouts instead of
    // treating padding or an out-of-bounds field as point data.
    bool validRecords(const pcl::PCLPointCloud2& cloud)
    {
        const auto n = static_cast<std::size_t>(cloud.width) * cloud.height;
        if (cloud.is_bigendian || !cloud.point_step || n > INT_MAX ||
            n * cloud.point_step != cloud.data.size() ||
            (n && cloud.row_step != static_cast<std::size_t>(cloud.width) * cloud.point_step))
            return false;
        for (const auto& field : cloud.fields)
        {
            const int size = datatypeSize(field.datatype);
            if (!size || !field.count || field.offset > cloud.point_step ||
                field.count > (cloud.point_step - field.offset) / size) return false;
        }
        return true;
    }

    std::unique_ptr<PcdFieldsHandle> makeResult(const PcdFieldsHandle& source)
    {
        auto result = std::make_unique<PcdFieldsHandle>();
        result->origin = source.origin;
        result->orientation = source.orientation;
        auto& dest = result->cloud;
        dest.header = source.cloud.header;
        dest.fields = source.cloud.fields;
        dest.point_step = source.cloud.point_step;
        dest.is_bigendian = source.cloud.is_bigendian;
        dest.is_dense = source.cloud.is_dense;
        dest.height = 1;
        return result;
    }

    int finishResult(std::unique_ptr<PcdFieldsHandle> result, void** output)
    {
        auto& cloud = result->cloud;
        if (cloud.data.size() > UINT32_MAX) return pcl_csharp::algorithm_failed;
        cloud.row_step = static_cast<std::uint32_t>(cloud.data.size());
        cloud.width = cloud.row_step / cloud.point_step;
        *output = result.release();
        return 0;
    }

    using Field = pcl::PCLPointField;
    bool floating(const Field& field)
    {
        return field.datatype == Field::FLOAT32 || field.datatype == Field::FLOAT64;
    }

    // A preceding byte or short field can leave floating values unaligned.
    double readNumber(const unsigned char* data, bool single)
    {
        if (single)
        {
            float value;
            std::memcpy(&value, data, sizeof(value));
            return value;
        }
        double value;
        std::memcpy(&value, data, sizeof(value));
        return value;
    }

    struct VoxelRow
    {
        std::array<std::int64_t, 3> key; // z, y, x, as in PCL's linear grid order
        int index;
    };

    void averageField(const Field& field, const pcl::PCLPointCloud2& cloud, const VoxelRow* first,
                      const VoxelRow* end, unsigned char* target)
    {
        const bool single = field.datatype == Field::FLOAT32;
        const auto size = datatypeSize(field.datatype);
        for (std::uint32_t c = 0; c < field.count; ++c)
        {
            const auto offset = field.offset + c * size;
            double mean = 0;
            int count = 0;
            for (auto row = first; row != end; ++row)
            {
                const auto base = static_cast<std::size_t>(row->index) * cloud.point_step;
                const double value = readNumber(cloud.data.data() + base + offset, single);
                if (!std::isfinite(value)) continue;
                ++count;
                // Avoid overflow of value - mean for opposite-sign Float64 extremes.
                if (std::signbit(mean) != std::signbit(value))
                    mean = mean * ((count - 1.0) / count) + value / count;
                else
                    mean += (value - mean) / count;
            }
            if (!count) continue; // Keep the first point's non-finite value.
            if (single)
            {
                const float f = static_cast<float>(mean);
                std::memcpy(target + offset, &f, sizeof(f));
            }
            else std::memcpy(target + offset, &mean, sizeof(mean));
        }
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

PCL_CSHARP_EXPORT int __stdcall pcdFieldsExtractIndices(
    void* handle, const int* indices, int count, int negative, void** output)
{
    if (!output) return pcl_csharp::invalid_argument;
    *output = nullptr;
    const auto* source = static_cast<const PcdFieldsHandle*>(handle);
    if (!source || count < 0 || (count && !indices) || !validRecords(source->cloud))
        return pcl_csharp::invalid_argument;
    try
    {
        const auto& cloud = source->cloud;
        const int points = fieldPointCount(cloud);
        auto result = makeResult(*source);
        auto& data = result->cloud.data;
        const std::size_t stride = cloud.point_step;
        if (!negative) data.reserve(static_cast<std::size_t>(std::min(points, count)) * stride);
        std::vector<bool> selected(points);
        auto append = [&](int i) {
            const auto* record = cloud.data.data() + i * stride;
            data.insert(data.end(), record, record + stride);
        };
        for (int k = 0; k < count; ++k)
        {
            const int i = indices[k];
            if (i < 0 || i >= points) return pcl_csharp::invalid_argument;
            if (!negative && !selected[i]) append(i);
            selected[i] = true;
        }
        if (negative)
            for (int i = 0; i < points; ++i)
                if (!selected[i]) append(i);
        return finishResult(std::move(result), output);
    }
    catch (...) { return pcl_csharp::algorithm_failed; }
}

PCL_CSHARP_EXPORT int __stdcall pcdFieldsVoxelDownSample(
    void* handle, double leaf_size, const int* preserve_fields, int preserve_count, void** output)
{
    if (!output) return pcl_csharp::invalid_argument;
    *output = nullptr;
    const auto* source = static_cast<const PcdFieldsHandle*>(handle);
    if (!source || !validRecords(source->cloud) || !std::isfinite(leaf_size) || leaf_size <= 0 ||
        preserve_count < 0 || (preserve_count && !preserve_fields)) return pcl_csharp::invalid_argument;
    try
    {
        const auto& cloud = source->cloud;
        std::vector<bool> keep(cloud.fields.size());
        for (int i = 0; i < preserve_count; ++i)
        {
            const int index = preserve_fields[i];
            if (index < 0 || static_cast<std::size_t>(index) >= keep.size()) return pcl_csharp::invalid_argument;
            keep[index] = true;
        }
        const int axes[] = {findFieldIndex(cloud, "z"), findFieldIndex(cloud, "y"), findFieldIndex(cloud, "x")};
        for (int i : axes)
            if (i < 0 || keep[i] || cloud.fields[i].count != 1 || !floating(cloud.fields[i]))
                return pcl_csharp::invalid_argument;

        // VoxelGrid's generic float accumulators cannot preserve arbitrary
        // packed fields, vector components and discrete identifiers.
        std::vector<const Field*> averages;
        for (std::size_t i = 0; i < cloud.fields.size(); ++i)
        {
            const auto& f = cloud.fields[i];
            if (!keep[i] && floating(f) && f.name != "sid" && f.name != "label" &&
                f.name != "rgb" && f.name != "rgba" && f.name != "_")
                averages.push_back(&f);
        }

        const std::size_t stride = cloud.point_step;
        const int points = fieldPointCount(cloud);
        std::vector<VoxelRow> rows;
        rows.reserve(points);
        const float leaf = static_cast<float>(leaf_size);
        const float inverse = leaf > 0 ? 1.0f / leaf : 0.0f;
        for (int i = 0; i < points; ++i)
        {
            const auto* record = cloud.data.data() + i * stride;
            VoxelRow row{{}, i};
            bool valid = true;
            for (int axis = 0; axis < 3; ++axis)
            {
                const auto& field = cloud.fields[axes[axis]];
                const bool single = field.datatype == Field::FLOAT32;
                const double v = readNumber(record + field.offset, single);
                if (!std::isfinite(v)) { valid = false; break; }
                // Match PCL's Float32 grid at voxel boundaries.
                const double grid = single && std::isfinite(inverse) && inverse > 0
                    ? static_cast<float>(v) * inverse : v / leaf_size;
                if (!(grid >= -0x1p63 && grid < 0x1p63)) return pcl_csharp::invalid_argument;
                row.key[axis] = static_cast<std::int64_t>(std::floor(grid));
            }
            if (valid) rows.push_back(row);
        }
        std::stable_sort(rows.begin(), rows.end(), [](const VoxelRow& a, const VoxelRow& b) {
            return a.key < b.key;
        });

        auto result = makeResult(*source);
        auto& data = result->cloud.data;
        for (std::size_t start = 0; start < rows.size();)
        {
            auto end = start + 1;
            while (end < rows.size() && rows[end].key == rows[start].key) ++end;
            const auto* first = cloud.data.data() + rows[start].index * stride;
            data.insert(data.end(), first, first + stride);
            if (end - start > 1)
                for (const auto* field : averages)
                    averageField(*field, cloud, rows.data() + start, rows.data() + end, data.data() + data.size() - stride);
            start = end;
        }
        return finishResult(std::move(result), output);
    }
    catch (...) { return pcl_csharp::algorithm_failed; }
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
            path, fields->cloud, fields->origin, fields->orientation, binary != 0);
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
