#include <pcl/PointIndices.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace
{
    // Match PointBuffer.cs and PointTypes.cs. Never reinterpret a PCL vector
    // as a managed array: PCL pads XYZ and stores color channels in BGRA order.
    enum class Kind : int { XYZ, XYZI, XYZRGB, XYZRGBA, XYZNormal, Normal, WithRange };
    enum class Operation : int { Read, Write, Append, CopyTo };
    constexpr int badIndex = -1, tooSmall = -2, failed = -3, overflow = -4;

    struct XYZ { float x, y, z; };
    struct XYZI { float x, y, z, intensity; };
    struct RGB { float x, y, z; std::uint8_t r, g, b, padding; };
    struct RGBA { float x, y, z; std::uint8_t r, g, b, a; };
    struct XYZNormal { float x, y, z, nx, ny, nz, curvature; };
    struct Normal { float nx, ny, nz, curvature; };
    struct WithRange { float x, y, z, range; };

    XYZ pack(const pcl::PointXYZ& p) { return {p.x, p.y, p.z}; }
    XYZI pack(const pcl::PointXYZI& p) { return {p.x, p.y, p.z, p.intensity}; }
    RGB pack(const pcl::PointXYZRGB& p) { return {p.x, p.y, p.z, p.r, p.g, p.b, 0}; }
    RGBA pack(const pcl::PointXYZRGBA& p) { return {p.x, p.y, p.z, p.r, p.g, p.b, p.a}; }
    XYZNormal pack(const pcl::PointNormal& p)
    {
        return {p.x, p.y, p.z, p.normal_x, p.normal_y, p.normal_z, p.curvature};
    }
    Normal pack(const pcl::Normal& p) { return {p.normal_x, p.normal_y, p.normal_z, p.curvature}; }
    WithRange pack(const pcl::PointWithRange& p) { return {p.x, p.y, p.z, p.range}; }

    pcl::PointXYZ unpack(const XYZ& p) { return {p.x, p.y, p.z}; }
    pcl::PointXYZI unpack(const XYZI& p) { return {p.x, p.y, p.z, p.intensity}; }
    pcl::PointXYZRGB unpack(const RGB& p) { return {p.x, p.y, p.z, p.r, p.g, p.b}; }
    pcl::PointXYZRGBA unpack(const RGBA& p) { return {p.x, p.y, p.z, p.r, p.g, p.b, p.a}; }
    pcl::PointNormal unpack(const XYZNormal& p)
    {
        return {p.x, p.y, p.z, p.nx, p.ny, p.nz, p.curvature};
    }
    pcl::Normal unpack(const Normal& p) { return {p.nx, p.ny, p.nz, p.curvature}; }
    pcl::PointWithRange unpack(const WithRange& p) { return {p.x, p.y, p.z, p.range}; }

    template<typename T>
    bool finiteXYZ(const T& p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
    template<typename T>
    bool finiteNormal(const T& p)
    {
        return std::isfinite(p.nx) && std::isfinite(p.ny) && std::isfinite(p.nz) && std::isfinite(p.curvature);
    }
    template<typename T>
    bool valid(const T& p) { return finiteXYZ(p); }
    bool valid(const XYZI& p) { return finiteXYZ(p) && std::isfinite(p.intensity); }
    bool valid(const WithRange& p) { return finiteXYZ(p) && std::isfinite(p.range); }
    bool valid(const Normal& p) { return finiteNormal(p); }
    bool valid(const XYZNormal& p) { return finiteXYZ(p) && finiteNormal(p); }

    template<typename Value>
    int transfer(void* handle, Operation op, int index, void* buffer, int count, int stride)
    {
        using Point = decltype(unpack(Value{}));
        if (stride != sizeof(Value)) return failed;
        auto& cloud = *static_cast<pcl::PointCloud<Point>*>(handle);
        auto* data = static_cast<Value*>(buffer);
        const auto size = cloud.size();
        const auto capacity = static_cast<std::size_t>(count);

        switch (op)
        {
        case Operation::Read:
        case Operation::Write:
            if (count != 1 || index < 0 || static_cast<std::size_t>(index) >= size) return badIndex;
            if (op == Operation::Read)
                *data = pack(cloud.points[index]);
            else
            {
                cloud.points[index] = unpack(*data);
                if (!valid(*data)) cloud.is_dense = false;
            }
            return 1;
        case Operation::CopyTo:
            if (capacity < size) return tooSmall;
            for (std::size_t i = 0; i < size; ++i)
                data[i] = pack(cloud.points[i]);
            return static_cast<int>(size);
        case Operation::Append:
            if (count == 0) return 0;
            if (size > std::numeric_limits<int>::max() - capacity) return overflow;
            cloud.points.resize(size + capacity);
            for (std::size_t i = 0; i < capacity; ++i)
            {
                cloud.points[size + i] = unpack(data[i]);
                if (!valid(data[i])) cloud.is_dense = false;
            }
            cloud.width = static_cast<std::uint32_t>(cloud.size());
            cloud.height = 1;
            return count;
        default:
            return failed;
        }
    }
}

extern "C" __declspec(dllexport) int __stdcall pointCloudTransfer(
    void* handle, Kind kind, Operation op, int index, void* buffer, int count, int stride)
{
    if (!handle || count < 0 || (count > 0 && !buffer)) return failed;
    try
    {
        switch (kind)
        {
        case Kind::XYZ: return transfer<XYZ>(handle, op, index, buffer, count, stride);
        case Kind::XYZI: return transfer<XYZI>(handle, op, index, buffer, count, stride);
        case Kind::XYZRGB: return transfer<RGB>(handle, op, index, buffer, count, stride);
        case Kind::XYZRGBA: return transfer<RGBA>(handle, op, index, buffer, count, stride);
        case Kind::XYZNormal: return transfer<XYZNormal>(handle, op, index, buffer, count, stride);
        case Kind::Normal: return transfer<Normal>(handle, op, index, buffer, count, stride);
        case Kind::WithRange: return transfer<WithRange>(handle, op, index, buffer, count, stride);
        default: return failed;
        }
    }
    catch (...) { return failed; }
}

extern "C" __declspec(dllexport) int __stdcall pointIndicesCopy(
    const std::vector<pcl::PointIndices>* clusters, int index, int* output, int capacity)
{
    if (!clusters || capacity < 0 || (!output && capacity != 0)) return failed;
    if (index < 0 || static_cast<std::size_t>(index) >= clusters->size()) return badIndex;

    const auto& indices = (*clusters)[index].indices;
    if (indices.size() > static_cast<std::size_t>(std::numeric_limits<int>::max())) return overflow;
    const auto count = static_cast<int>(indices.size());
    if (!output) return count;
    if (capacity < count) return tooSmall;
    std::copy(indices.begin(), indices.end(), output);
    return count;
}
