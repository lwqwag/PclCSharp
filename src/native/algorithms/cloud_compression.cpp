#include "pcl_csharp/cloud_api.h"

#include <pcl/compression/octree_pointcloud_compression.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <type_traits>

namespace
{
    using Xyz = pcl::PointXYZ;
    using Rgba = pcl::PointXYZRGBA;
    template <class Point> using Stream = pcl::io::OctreePointCloudCompression<Point>;

    // PCL 1.15 writes a marker, a uint32 frame ID and a one-byte I-frame flag.
    constexpr char marker[] = "<PCL-OCT-COMPRESSED>";
    constexpr std::size_t keyOffset = sizeof(marker) - 1 + sizeof(std::uint32_t);
    constexpr std::size_t headerSize = 4 + sizeof(std::uint32_t) + sizeof(std::uint64_t);
    constexpr std::size_t overhead = headerSize + sizeof(std::uint64_t);

    // FNV-1a detects accidental corruption and links each predictive frame to
    // its predecessor. Only decode streams from trusted encoders.
    std::uint64_t fingerprint(const char* data, std::size_t size)
    {
        std::uint64_t hash = 14695981039346656037ULL;
        for (std::size_t i = 0; i < size; ++i)
            hash = (hash ^ static_cast<unsigned char>(data[i])) * 1099511628211ULL;
        return hash;
    }

    template <typename T>
    T readValue(const char* data)
    {
        T value;
        std::memcpy(&value, data, sizeof(value));
        return value;
    }

    bool validHeader(const char* payload, std::size_t length, bool rgba)
    {
        if (length <= keyOffset || std::memcmp(payload, marker, sizeof(marker) - 1) != 0) return false;
        if (payload[keyOffset] == 0) return length > keyOffset + 1 + sizeof(std::uint64_t);
        // I-frame: voxel flag, color flag, point count, grid size, color depth,
        // point precision and six doubles for the bounding box.
        constexpr auto configSize = 3 + sizeof(std::uint64_t) + 8 * sizeof(double);
        return payload[keyOffset] == 1 && length > keyOffset + 1 + configSize + sizeof(std::uint64_t) &&
            payload[keyOffset + 2] == static_cast<char>(rgba);
    }

    struct Codec
    {
        int profile;
        bool decoder;
        std::unique_ptr<Stream<Xyz>> xyz;
        std::unique_ptr<Stream<Rgba>> rgba;
        std::string buffer;
        std::uint64_t previous = 0;

        void reset()
        {
            xyz.reset();
            rgba.reset();
            buffer.clear();
            previous = 0;
        }

        template <typename Point>
        int encode(const pcl::PointCloud<Point>* input, std::unique_ptr<Stream<Point>>& stream,
                   const char** bytes, int* key)
        {
            constexpr bool color = std::is_same_v<Point, Rgba>;
            if (input->empty() || input->size() > std::numeric_limits<int>::max() / 3)
                return pcl_csharp::invalid_argument;
            // All online profiles use 0.01 voxels. Leave room for PCL's
            // signed depth shifts and expansion across subsequent frames.
            constexpr double limit = 0.01 * (1u << 27);
            for (const auto& point : *input)
                if (!(std::abs(point.x) < limit && std::abs(point.y) < limit && std::abs(point.z) < limit))
                    return pcl_csharp::invalid_argument;

            if (!stream)
            {
                reset();
                const auto mode = static_cast<pcl::io::compression_Profiles_e>(profile * 2 + int(color));
                stream = std::make_unique<Stream<Point>>(mode);
            }
            std::ostringstream out(std::ios::binary);
            out.exceptions(std::ios::badbit | std::ios::failbit);
            typename pcl::PointCloud<Point>::ConstPtr source(input, [](const auto*) {});
            stream->encodePointCloud(source, out);
            stream->setInputCloud({});
            const auto payload = out.str();
            if (!validHeader(payload.data(), payload.size(), color) ||
                payload.size() > std::numeric_limits<int>::max() - overhead)
            {
                reset();
                return pcl_csharp::algorithm_failed;
            }

            *key = payload[keyOffset];
            const std::uint32_t size = static_cast<std::uint32_t>(payload.size());
            const std::uint64_t parent = *key ? 0 : previous;
            buffer.assign(color ? "OCR1" : "OCX1", 4);
            buffer.append(reinterpret_cast<const char*>(&size), sizeof(size));
            buffer.append(reinterpret_cast<const char*>(&parent), sizeof(parent));
            buffer.append(payload);
            previous = fingerprint(buffer.data(), buffer.size());
            buffer.append(reinterpret_cast<const char*>(&previous), sizeof(previous));
            *bytes = buffer.data();
            return static_cast<int>(buffer.size());
        }

        template <typename Point>
        int decode(const char* data, std::size_t size, std::unique_ptr<Stream<Point>>& stream,
                   pcl::PointCloud<Point>* output)
        {
            constexpr bool color = std::is_same_v<Point, Rgba>;
            // Never let PCL scan an incomplete stream for the next marker.
            if (size <= overhead || std::memcmp(data, color ? "OCR1" : "OCX1", 4) != 0 ||
                readValue<std::uint32_t>(data + 4) != size - overhead)
                return pcl_csharp::invalid_argument;
            const auto hash = readValue<std::uint64_t>(data + size - sizeof(std::uint64_t));
            const auto payload = data + headerSize;
            if (fingerprint(data, size - sizeof(hash)) != hash || !validHeader(payload, size - overhead, color))
                return pcl_csharp::invalid_argument;
            const auto parent = readValue<std::uint64_t>(data + 8);
            if (payload[keyOffset])
            {
                if (parent != 0) return pcl_csharp::invalid_argument;
                reset();
                stream = std::make_unique<Stream<Point>>();
            }
            else if (!stream || parent != previous)
                return pcl_csharp::invalid_argument;

            std::istringstream in(std::string(payload, size - overhead), std::ios::binary);
            in.exceptions(std::ios::badbit | std::ios::failbit);
            auto result = std::make_shared<pcl::PointCloud<Point>>();
            stream->decodePointCloud(in, result);
            if (result->empty() || in.rdbuf()->in_avail() != 0)
            {
                reset();
                return pcl_csharp::algorithm_failed;
            }
            if constexpr (color)
                for (auto& p : *result) p.a = 255;
            *output = std::move(*result);
            previous = hash;
            return 0;
        }
    };
}

PCL_CSHARP_EXPORT void* __stdcall octreeCodecCreate(int profile, int decoder)
{
    if (profile < 0 || profile > 2) return nullptr;
    try { return new Codec{profile, decoder != 0}; }
    catch (...) { return nullptr; }
}

PCL_CSHARP_EXPORT void __stdcall octreeCodecDestroy(void* codec)
{
    delete static_cast<Codec*>(codec);
}

PCL_CSHARP_EXPORT void __stdcall octreeCodecReset(void* codec)
{
    if (codec) static_cast<Codec*>(codec)->reset();
}

PCL_CSHARP_EXPORT int __stdcall octreeCodecEncode(void* codec, const void* input, int rgba,
    const char** bytes, int* key_frame)
{
    auto* state = static_cast<Codec*>(codec);
    if (!state || state->decoder || !input || !bytes || !key_frame) return pcl_csharp::invalid_argument;
    *bytes = nullptr;
    *key_frame = 0;
    try
    {
        return rgba
            ? state->encode(static_cast<const pcl::PointCloud<Rgba>*>(input), state->rgba, bytes, key_frame)
            : state->encode(static_cast<const pcl::PointCloud<Xyz>*>(input), state->xyz, bytes, key_frame);
    }
    catch (...) { state->reset(); return pcl_csharp::algorithm_failed; }
}

PCL_CSHARP_EXPORT int __stdcall octreeCodecDecode(void* codec, const char* bytes, int length, void* output, int rgba)
{
    auto* state = static_cast<Codec*>(codec);
    if (!state || !state->decoder || !bytes || length <= 0 || !output) return pcl_csharp::invalid_argument;
    try
    {
        return rgba
            ? state->decode(bytes, length, state->rgba, static_cast<pcl::PointCloud<Rgba>*>(output))
            : state->decode(bytes, length, state->xyz, static_cast<pcl::PointCloud<Xyz>*>(output));
    }
    catch (...) { state->reset(); return pcl_csharp::algorithm_failed; }
}
