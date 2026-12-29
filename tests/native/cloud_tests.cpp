#include "pcl_csharp/cloud_api.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <filesystem>
#include <fstream>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/PCLPointField.h>
#include <pcl/filters/conditional_removal.h>
#include <pcl/point_types.h>

extern "C" __declspec(dllimport) void* __stdcall createXyzI();
extern "C" __declspec(dllimport) void __stdcall deleteXyzI(void* cloud);
extern "C" __declspec(dllimport) int __stdcall countXyzI(void* cloud);
extern "C" __declspec(dllimport) void __stdcall pushXyzI(void* cloud, double x, double y, double z, double intensity);
extern "C" __declspec(dllimport) void __stdcall getXyzI(void* cloud, int index, double* values);
extern "C" __declspec(dllimport) int __stdcall concatenateXyzI(const void* first, const void* second, void* output);
extern "C" __declspec(dllimport) int __stdcall loadPcdFile(char* path, pcl::PointCloud<pcl::PointXYZ>* cloud);
extern "C" __declspec(dllimport) void* __stdcall createPointWithRange();
extern "C" __declspec(dllimport) void __stdcall deletePointWithRange(void* cloud);
extern "C" __declspec(dllimport) int __stdcall countPointWithRange(void* cloud);
extern "C" __declspec(dllimport) void __stdcall pushPointWithRange(void* cloud, double x, double y, double z, double range);
extern "C" __declspec(dllimport) void __stdcall getPointWithRange(void* cloud, int index, double* values);
extern "C" __declspec(dllimport) int __stdcall savePointWithRange(const char* path, void* cloud, int binary);
extern "C" __declspec(dllimport) int __stdcall loadPointWithRange(const char* path, void* cloud);

namespace
{
    using pcl_csharp::Cloud;
    using pcl_csharp::invalid_argument;

    void require(bool condition, const char* message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    bool near(double actual, double expected, double tolerance = 1e-4)
    {
        return std::abs(actual - expected) <= tolerance;
    }

    Cloud makePlane(bool noisy = false)
    {
        Cloud cloud;
        for (int x = 0; x < 7; ++x)
            for (int y = 0; y < 7; ++y)
                cloud.emplace_back(x * 0.2f, y * 0.2f, noisy ? (x + y) % 2 * 0.03f : 0.0f);
        return cloud;
    }

    Cloud makeVolume(float dx = 0, float dy = 0, float dz = 0)
    {
        Cloud cloud;
        for (int x = 0; x < 10; ++x)
            for (int y = 0; y < 7; ++y)
                for (int z = 0; z < 5; ++z)
                    cloud.emplace_back(dx + x * 0.21f + (y % 3) * 0.007f,
                        dy + y * 0.18f + z * 0.013f, dz + z * 0.16f + x * 0.002f);
        return cloud;
    }

    void filters()
    {
        Cloud input;
        input.emplace_back(-1, 0, 0);
        input.emplace_back(0, 0, 1);
        input.emplace_back(1, 0, 2);
        input.emplace_back(2, 0, 3);
        input.emplace_back(std::numeric_limits<float>::quiet_NaN(), 0, 0);
        input.emplace_back(0, 0, std::numeric_limits<float>::infinity());
        Cloud cleaned;
        require(cloudRemoveNonFinite(&input, &cleaned) == 0, "RemoveNonFinite failed");
        require(input.size() == 6 && cleaned.size() == 4 && cleaned.is_dense, "Expected four finite points");

        Cloud output;
        require(cloudCropBox(&cleaned, &output, 0, 0, 0, 1, 0, 2, 0) == 0, "CropBox failed");
        require(output.size() == 2 && output[0].x == 0 && output[1].x == 1, "Box must include both boundaries");
        require(cloudCropBox(&cleaned, &output, 0, 0, 0, 1, 0, 2, 1) == 0, "Inverted CropBox failed");
        require(output.size() == 2 && output[0].x == -1 && output[1].x == 2, "Expected the box complement");

        Cloud repeat;
        require(cloudRandomSample(&cleaned, &output, 2, 42) == 0, "RandomSample failed");
        require(cloudRandomSample(&cleaned, &repeat, 2, 42) == 0, "Repeated RandomSample failed");
        require(output.size() == 2 && repeat.size() == 2 && output[0].x != output[1].x, "Expected two distinct points");
        require(output[0].x == repeat[0].x && output[1].x == repeat[1].x, "Equal seeds must select equal points");
        require(cloudRandomSample(&cleaned, &output, 0, 42) == 0 && output.empty(), "Zero sample size must be empty");
    }

    void extractIndices()
    {
        Cloud input;
        for (int i = 0; i < 5; ++i)
            input.emplace_back(static_cast<float>(i), 0, 0);
        Cloud output;
        const int selected[] = { 4, 1 };
        require(cloudExtractIndices(&input, &output, selected, 2, 0) == 0, "ExtractIndices failed");
        require(output.size() == 2 && output[0].x == 4 && output[1].x == 1, "Expected indices in selection order");
        require(cloudExtractIndices(&input, &output, selected, 2, 1) == 0, "Inverted ExtractIndices failed");
        require(output.size() == 3 && output[0].x == 0 && output[1].x == 2 && output[2].x == 3, "Unexpected complement");
        require(cloudExtractIndices(&input, &input, selected, 2, 0) == 0, "In-place extraction failed");
        require(input.size() == 2 && input[0].x == 4 && input[1].x == 1, "In-place extraction damaged input before copying");

        pcl::PointCloud<pcl::Normal> normals;
        normals.emplace_back(4, 0, 1, 0);
        normals.emplace_back(1, 0, 1, 0);
        const int order[] = {1, 0};
        require(cloudExtractIndices(&input, &input, order, 2, 0) == 0 &&
                cloudExtractNormalIndices(&normals, &normals, order, 2, 0) == 0 &&
                input[0].x == 1 && normals[0].normal_x == 1 && normals[1].normal_x == 4,
                "Full permutation must keep normals aligned");
        const int outside = 2;
        require(cloudExtractNormalIndices(&normals, &normals, &outside, 1, 0) == invalid_argument &&
                normals.size() == 2, "Out-of-range normal index modified output");
    }

    void planeProjection()
    {
        Cloud input;
        input.emplace_back(1, 2, 3);
        input.emplace_back(-3, 4, -5);
        Cloud output;
        require(cloudProjectOnPlane(&input, &output, 0, 0, 2, -4) == 0, "Projection failed");
        require(output.size() == 2 && near(output[0].z, 2) && near(output[1].z, 2), "Projection must normalize the plane coefficients");
        require(near(output[0].x, 1) && near(output[1].y, 4), "Projection moved a point along the plane");
    }

    void features()
    {
        const auto input = makePlane();
        const auto count = static_cast<int>(input.size());
        std::vector<float> normals(input.size() * 4);
        require(cloudEstimateNormals(&input, 0.45, normals.data(), count) == 0, "Normal estimation failed");
        for (std::size_t point = 0; point < input.size(); ++point)
        {
            const auto offset = point * 4;
            require(near(std::abs(normals[offset + 2]), 1) && near(normals[offset + 3], 0),
                "Expected a vertical normal and zero curvature on the plane");
        }

        std::vector<float> descriptors(input.size() * 33);
        require(cloudEstimateFpfh(&input, 0.45, 0.65, descriptors.data(), count) == 0, "FPFH failed");
        for (std::size_t point = 0; point < input.size(); ++point)
        {
            const auto begin = descriptors.begin() + point * 33;
            const auto end = begin + 33;
            require(std::all_of(begin, end, [](float value) { return std::isfinite(value) && value >= 0; }),
                "FPFH bins must be finite and non-negative");
            require(std::any_of(begin, end, [](float value) { return value > 0; }), "Expected a histogram for every point");
        }
        require(cloudEstimateFpfh(&input, 0.01, 0.02, descriptors.data(), count) == invalid_argument,
            "FPFH must reject neighborhoods without finite normals");
    }

    void parallelFeatures()
    {
        const int openmp = cloudFeaturesOpenMpAvailable();
        require(openmp == 0 || openmp == 1, "OpenMP capability must be 0 or 1");
        std::cout << "Feature OpenMP available: " << openmp << '\n';

        Cloud input;
        for (int i = 0; i < 48; ++i)
            for (int j = 0; j < 43; ++j)
            {
                const double x = .01 * (i + .09 * std::sin(i + 2 * j));
                const double y = .01 * (j + .12 * std::cos(2 * i - j));
                const double z = .7 + .014 * std::sin(21 * x + 11 * y) + .011 * std::cos(35 * y - 4 * x)
                    + .006 * std::sin(61 * x * y + 5 * x);
                input.emplace_back(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
            }

        const int count = static_cast<int>(input.size());
        const int full_shot_size = count * 352;
        constexpr double normal_radius = .029;
        constexpr double fpfh_radius = .052;
        constexpr double shot_radius = .064;
        constexpr int neighbors = 20;
        using NormalCloud = pcl::PointCloud<pcl::Normal>;

        auto compare = [&](const std::vector<float>& serial, const std::vector<float>& threaded,
            double tolerance, bool allow_nan, const char* feature, int threads)
        {
            const std::string context = std::string(feature) + " with " + std::to_string(threads) + " thread(s)";
            require(serial.size() == threaded.size(), (context + " changed output size").c_str());
            double max_error = 0;
            std::size_t finite_count = 0;
            for (std::size_t i = 0; i < serial.size(); ++i)
            {
                if (allow_nan && std::isnan(serial[i]))
                {
                    if (!std::isnan(threaded[i]))
                        throw std::runtime_error(context + " changed validity at output index " + std::to_string(i));
                    continue;
                }
                if (!std::isfinite(serial[i]) || !std::isfinite(threaded[i]))
                    throw std::runtime_error(context + " produced non-finite output at index " + std::to_string(i));
                ++finite_count;
                max_error = (std::max)(max_error, std::abs(static_cast<double>(serial[i]) - threaded[i]));
            }
            require(finite_count != 0, (context + " did not produce any finite output").c_str());
            if (!openmp || threads == 1) tolerance = 0;
            require(max_error <= tolerance, (context + " maximum difference " + std::to_string(max_error)).c_str());
        };

        auto flatten = [](const NormalCloud& cloud)
        {
            std::vector<float> values;
            values.reserve(cloud.size() * 4);
            for (const auto& normal : cloud)
            {
                values.push_back(normal.normal_x);
                values.push_back(normal.normal_y);
                values.push_back(normal.normal_z);
                values.push_back(normal.curvature);
            }
            return values;
        };

        std::vector<float> serial_radius(count * 4), radius(count * 4);
        require(cloudEstimateNormals(&input, normal_radius, serial_radius.data(), count) == 0,
            "Legacy radius normals failed");
        NormalCloud serial_k, k;
        require(cloudEstimateNormalsKSearch(&input, neighbors, &serial_k) == 0 && serial_k.size() == input.size(),
            "Legacy K-neighbor normals failed");
        const auto serial_k_values = flatten(serial_k);
        std::vector<float> serial_fpfh(count * 33), fpfh(count * 33);
        require(cloudEstimateFpfh(&input, normal_radius, fpfh_radius, serial_fpfh.data(), count) == 0,
            "Legacy FPFH failed");
        require(std::any_of(serial_fpfh.begin(), serial_fpfh.end(), [](float bin) { return bin > 0; }),
            "FPFH produced no histogram");
        std::vector<float> serial_shot(full_shot_size), shot(full_shot_size);
        require(cloudComputeShot352(&input, &serial_k, shot_radius, serial_shot.data(), count) == 0,
            "Legacy SHOT failed");
        require(std::any_of(serial_shot.begin(), serial_shot.end(), [](float bin) { return bin > 0; }),
            "SHOT produced no usable descriptor");

        // A distant point has no usable BOARD frame. Repeated, disordered indices exercise row mapping.
        Cloud sparse = input;
        sparse.emplace_back(5, 6, 7);
        NormalCloud sparse_normals = serial_k;
        sparse_normals.emplace_back(0, 0, 1, 0);
        const std::array<int, 5> indices{ 230, 8, 230, count, 1007 };
        const int rows = static_cast<int>(indices.size());
        std::vector<float> serial_subset_normals(rows * 4), subset_normals(rows * 4);
        require(cloudEstimateNormalsIndices(&sparse, normal_radius, indices.data(), rows,
            serial_subset_normals.data(), static_cast<int>(serial_subset_normals.size())) == 0,
            "Legacy indexed normals failed");
        require(std::isnan(serial_subset_normals[3 * 4]), "Expected an invalid normal at the isolated point");
        std::vector<float> serial_frames(rows * 9), frames(rows * 9);
        std::vector<float> serial_indexed_shot(rows * 352), indexed_shot(rows * 352);
        require(cloudComputeKeypointFeatures(&sparse, &sparse_normals, shot_radius, indices.data(), rows,
            serial_frames.data(), serial_indexed_shot.data()) == 0, "Legacy indexed SHOT failed");
        require(std::isnan(serial_indexed_shot[3 * 352]), "Expected an invalid SHOT row at the isolated point");
        require(std::equal(serial_indexed_shot.begin(), serial_indexed_shot.begin() + 352,
            serial_indexed_shot.begin() + 2 * 352), "Repeated indices should repeat the SHOT row");

        for (const int threads : { 1, 2, 4 })
        {
            require(cloudEstimateNormalsWithThreads(&input, normal_radius, radius.data(), count, threads) == 0,
                "Threaded radius normals failed");
            compare(serial_radius, radius, 1e-5, false, "Radius normals", threads);
            require(cloudEstimateNormalsKSearchWithThreads(&input, neighbors, &k, threads) == 0 &&
                k.size() == input.size() && k.is_dense == serial_k.is_dense, "Threaded K-neighbor normals failed");
            compare(serial_k_values, flatten(k), 1e-5, false, "K-neighbor normals", threads);
            require(cloudEstimateNormalsIndicesWithThreads(&sparse, normal_radius, indices.data(), rows,
                subset_normals.data(), static_cast<int>(subset_normals.size()), threads) == 0,
                "Threaded indexed normals failed");
            compare(serial_subset_normals, subset_normals, 1e-5, true, "Indexed normals", threads);
            require(cloudEstimateFpfhWithThreads(&input, normal_radius, fpfh_radius, fpfh.data(), count, threads) == 0,
                "Threaded FPFH failed");
            compare(serial_fpfh, fpfh, .001, false, "FPFH", threads);
            require(cloudComputeKeypointFeaturesWithThreads(&input, &serial_k, shot_radius, nullptr, count,
                nullptr, shot.data(), threads) == 0, "Threaded full-cloud SHOT failed");
            compare(serial_shot, shot, .0001, true, "SHOT", threads);
            require(cloudComputeKeypointFeaturesWithThreads(&sparse, &sparse_normals, shot_radius, indices.data(), rows,
                frames.data(), indexed_shot.data(), threads) == 0, "Threaded indexed SHOT failed");
            compare(serial_frames, frames, 0, true, "Indexed BOARD frames", threads);
            compare(serial_indexed_shot, indexed_shot, .0001, true, "Indexed SHOT", threads);
        }

        for (const int threads : { 0, -1 })
        {
            require(cloudEstimateNormalsWithThreads(&input, normal_radius, radius.data(), count, threads) == invalid_argument &&
                    cloudEstimateNormalsKSearchWithThreads(&input, neighbors, &k, threads) == invalid_argument &&
                    cloudEstimateNormalsIndicesWithThreads(&sparse, normal_radius, indices.data(), rows,
                        subset_normals.data(), static_cast<int>(subset_normals.size()), threads) == invalid_argument &&
                    cloudEstimateFpfhWithThreads(&input, normal_radius, fpfh_radius, fpfh.data(), count, threads) == invalid_argument &&
                    cloudComputeKeypointFeaturesWithThreads(&input, &serial_k, shot_radius, nullptr, count,
                        nullptr, shot.data(), threads) == invalid_argument,
                "Feature estimators must reject nonpositive thread counts");
        }
    }

    void iss()
    {
        const auto input = makeVolume();
        Cloud output;
        require(cloudDetectIssKeypoints(&input, &output, 0.65, 0.3, 0.995, 0.995, 4) == 0, "ISS failed");
        require(!output.empty() && output.size() < input.size(), "Expected a nonempty subset of keypoints");
        for (const auto& keypoint : output)
        {
            require(std::any_of(input.begin(), input.end(), [&](const auto& point)
            {
                return point.x == keypoint.x && point.y == keypoint.y && point.z == keypoint.z;
            }), "ISS returned a point outside the source cloud");
        }
    }

    void normalConsensus()
    {
        using Normals = pcl::PointCloud<pcl::Normal>;
        Cloud input;
        for (int x = -20; x <= 20; ++x)
            for (int y = -20; y <= 20; ++y)
                input.emplace_back(x * .04f, y * .04f, .1f + .0003f * std::sin(x + y));
        const int planeSize = static_cast<int>(input.size());
        for (int j = 0; j < 24; ++j)
            for (int i = 0; i < 48; ++i)
            {
                const float angle = i * 6.2831853f / 48;
                const float r = .2f + .0004f * std::sin(i + j);
                input.emplace_back(.1f + r * std::cos(angle), r * std::sin(angle), .25f + j * .025f);
            }
        for (int i = 0; i < 15; ++i) input.emplace_back(.7f, .6f + .02f * i, .8f + .01f * (i % 3));
        Normals normals;
        require(cloudEstimateNormalsKSearch(&input, 2, &normals) == invalid_argument, "Invalid k");
        require(cloudEstimateNormalsKSearch(&input, 12, &normals) == 0 && normals.size() == input.size(),
                "K-neighbor normal estimation failed");
        std::vector<int> indices(input.size());
        float values[7]{};
        const int count = cloudFitModelFromNormals(&input, &normals, 3, .01, 200, .05, 0, 1, 0,
            values, 4, indices.data(), static_cast<int>(indices.size()));
        require(count == planeSize && near(std::abs(values[2]), 1, .005), "Incorrect normal plane");
        Cloud rest;
        Normals remaining;
        require(cloudExtractIndices(&input, &rest, indices.data(), count, 1) == 0 &&
                cloudExtractNormalIndices(&normals, &remaining, indices.data(), count, 1) == 0 &&
                rest.size() == remaining.size() && rest.size() == 48 * 24 + 15,
                "Plane removal broke normal alignment");
        const auto fit = [&](const Normals& n, double minRadius, double maxRadius) {
            return cloudFitModelFromNormals(&rest, &n, 4, .012, 500, .04, minRadius, maxRadius,
                1, values, 7, indices.data(), static_cast<int>(rest.size()));
        };
        require(fit(normals, .15, .25) == invalid_argument, "Accepted unpaired normals");
        require(fit(remaining, .25, .15) == invalid_argument, "Accepted inverted radius range");
        const int cylinder = fit(remaining, .15, .25);
        require(cylinder >= 1050 && cylinder <= 48 * 24 && near(values[6], .2, .004) &&
                near(std::abs(values[5]), 1, .005), "Incorrect cylinder fit");
        for (int i = 0; i < cylinder; ++i)
            require(indices[i] >= 0 && indices[i] < 48 * 24, "Cylinder contains outliers");
        rest.resize(1);
        remaining.resize(1);
        require(fit(remaining, .15, .25) == 0, "Insufficient points should yield no fit");
    }

    void consensus()
    {
        auto input = makePlane();
        input.emplace_back(0.6f, 0.6f, 3.0f);
        std::array<float, 4> coefficients{};
        std::vector<int> indices(input.size());
        const auto count = static_cast<int>(indices.size());
        const int inliers = cloudFitConsensusModel(&input, 0, 0.01, 100, coefficients.data(),
            static_cast<int>(coefficients.size()), indices.data(), count);
        require(inliers == count - 1, "Plane fit should reject the elevated outlier");
        require(std::find(indices.begin(), indices.begin() + inliers, count - 1) == indices.begin() + inliers,
            "Plane fit returned the elevated outlier as an inlier");
        require(near(std::abs(coefficients[2]), 1) && near(coefficients[3], 0), "Unexpected plane coefficients");

        Cloud line;
        Cloud sphere;
        constexpr int point_count = 40;
        for (int i = 0; i < point_count; ++i)
        {
            const auto step = static_cast<float>(i);
            line.emplace_back(step, 2 * step, -step);
            const float z = 1.0f - (2 * step + 1) / point_count;
            const float angle = 2.39996323f * step;
            const float radius = 2 * std::sqrt(1 - z * z);
            sphere.emplace_back(1 + radius * std::cos(angle), -2 + radius * std::sin(angle), 3 + 2 * z);
        }

        std::array<int, point_count> fitted_indices{};
        std::array<float, 6> line_coefficients{};
        require(cloudFitConsensusModel(&line, 1, 0.01, 100, line_coefficients.data(), 6,
            fitted_indices.data(), point_count) == point_count, "Expected all points to lie on the fitted line");
        require(near(std::abs(line_coefficients[4]), 2 / std::sqrt(6.0)), "Unexpected fitted line direction");

        require(cloudFitConsensusModel(&sphere, 2, 0.01, 100, coefficients.data(), 4,
            fitted_indices.data(), point_count) == point_count, "Expected all points to lie on the fitted sphere");
        require(near(coefficients[0], 1) && near(coefficients[1], -2) && near(coefficients[2], 3) && near(coefficients[3], 2),
            "Unexpected fitted sphere center or radius");
    }

    void ground()
    {
        auto input = makePlane();
        input.emplace_back(0.6f, 0.6f, 3.0f);
        std::vector<int> indices(input.size());
        const auto count = static_cast<int>(indices.size());
        const int ground_count = cloudExtractGroundIndices(&input, 0.2f, 2, 0.7f, 0.1f, 0.6f, indices.data(), count);
        require(ground_count == count - 1, "Ground filter should keep all points on the plane");
        require(std::find(indices.begin(), indices.begin() + ground_count, count - 1) == indices.begin() + ground_count,
            "Ground filter kept the elevated return");
    }

    void smoothing()
    {
        const auto input = makePlane(true);
        Cloud output;
        require(cloudMovingLeastSquares(&input, &output, 0.5, 2) == 0, "MLS failed");
        require(output.size() == input.size(), "Expected every point to have enough neighbors");
        const auto residual = [](const Cloud& cloud)
        {
            double sum = 0;
            for (const auto& point : cloud)
                sum += std::abs(point.z - 0.015);
            return sum;
        };
        require(residual(output) < residual(input), "MLS did not reduce the plane residual");
    }

    void smoothingNormals()
    {
        const auto noisy = makePlane(true);
        Cloud xyz;
        pcl::PointCloud<pcl::PointNormal> result;
        require(cloudMovingLeastSquares(&noisy, &xyz, .5, 2) == 0 &&
                cloudMovingLeastSquaresWithNormals(&noisy, &result, .5, 2) == 0, "MLS outputs failed");
        require(result.size() == noisy.size() && result.size() == xyz.size(), "MLS output count");
        bool curved = false;
        for (std::size_t i = 0; i < result.size(); ++i)
        {
            const auto& p = result[i];
            require(near(p.x, xyz[i].x) && near(p.y, xyz[i].y) && near(p.z, xyz[i].z),
                    "MLS normal output changed smoothed positions");
            require(near(p.getNormalVector3fMap().norm(), 1) && std::abs(p.normal_z) > .95, "Noisy plane normal");
            require(p.curvature >= 0 && p.curvature < .05, "Invalid MLS curvature");
            curved |= p.curvature > 1e-6f;
        }
        require(curved, "Noisy plane curvature was never populated");

        auto tilted = makePlane();
        for (auto& p : tilted) p.z = 1 + .5f * p.x - .25f * p.y;
        tilted.emplace_back(20, 20, 20);
        require(cloudMovingLeastSquaresWithNormals(&tilted, &result, .55, 1) == 0 &&
                result.size() + 1 == tilted.size(), "MLS must skip the isolated point");
        for (const auto& p : result)
        {
            require(near(p.z, 1 + .5 * p.x - .25 * p.y), "Tilted plane projection");
            const double dot = (-2 * p.normal_x + p.normal_y + 4 * p.normal_z) / std::sqrt(21.0);
            require(near(std::abs(dot), 1) && near(p.curvature, 0), "Tilted plane normal or curvature");
        }
        const auto size = result.size();
        require(cloudMovingLeastSquaresWithNormals(&tilted, &result, 0, 2) == invalid_argument &&
                cloudMovingLeastSquaresWithNormals(&tilted, &result, .5, 46340) == invalid_argument,
                "Invalid MLS parameters");
        tilted[0].x = std::numeric_limits<float>::quiet_NaN();
        require(cloudMovingLeastSquaresWithNormals(&tilted, &result, .5, 2) == invalid_argument &&
                result.size() == size, "Bad input changed the previous MLS result");
        tilted.clear();
        require(cloudMovingLeastSquaresWithNormals(&tilted, &result, .5, 2) == 0 && result.empty(),
                "Empty input should clear the output");
    }

    void hulls()
    {
        const auto input = makePlane();
        Cloud vertices;
        pcl_csharp::HullFaces* faces = nullptr;
        const auto convex_count = cloudReconstructHull(&input, &vertices, 2, 0, &faces);
        std::unique_ptr<pcl_csharp::HullFaces, decltype(&cloudFreeHullFaces)> convex(faces, cloudFreeHullFaces);
        require(convex_count == 1 && vertices.size() == 4, "Expected one convex quadrilateral");
        std::array<int, 4> polygon{};
        require(cloudHullFaceSize(convex.get(), 0) == 4, "Expected four face indices");
        require(cloudCopyHullFace(convex.get(), 0, polygon.data(), 4) == 0, "Convex face copy failed");
        std::sort(polygon.begin(), polygon.end());
        require(polygon == std::array<int, 4>{ 0, 1, 2, 3 }, "Convex face must refer to all four vertices");
        require(cloudCopyHullFace(convex.get(), 0, polygon.data(), 3) == invalid_argument,
            "Incorrect destination size for a hull polygon must be rejected");

        const auto concave_count = cloudReconstructHull(&input, &vertices, 2, 0.4, &faces);
        std::unique_ptr<pcl_csharp::HullFaces, decltype(&cloudFreeHullFaces)> concave(faces, cloudFreeHullFaces);
        require(concave_count > 0 && vertices.size() >= 4, "Expected a concave hull with polygons");
        for (int face = 0; face < concave_count; ++face)
        {
            const int size = cloudHullFaceSize(concave.get(), face);
            require(size >= 3, "Expected polygons to have at least three vertices");
            std::vector<int> indices(size);
            require(cloudCopyHullFace(concave.get(), face, indices.data(), size) == 0, "Concave face copy failed");
            require(std::all_of(indices.begin(), indices.end(), [&](int index)
            {
                return index >= 0 && static_cast<std::size_t>(index) < vertices.size();
            }), "Concave face contains an out-of-range vertex index");
        }

        Cloud tetrahedron;
        tetrahedron.emplace_back(0, 0, 0);
        tetrahedron.emplace_back(1, 0, 0);
        tetrahedron.emplace_back(0, 1, 0);
        tetrahedron.emplace_back(0, 0, 1);
        const auto face_count = cloudReconstructHull(&tetrahedron, &vertices, 3, 0, &faces);
        std::unique_ptr<pcl_csharp::HullFaces, decltype(&cloudFreeHullFaces)> solid(faces, cloudFreeHullFaces);
        require(face_count == 4 && vertices.size() == 4, "Expected a tetrahedral hull");
        for (int face = 0; face < face_count; ++face)
            require(cloudHullFaceSize(solid.get(), face) == 3, "Tetrahedron faces must be triangles");
    }

    void checkTranslation(const std::array<float, 16>& matrix)
    {
        require(near(matrix[3], 0.035, 0.002) && near(matrix[7], -0.029, 0.002) && near(matrix[11], 0.026, 0.002),
            "Unexpected source-to-target translation in row-major matrix");
    }

    void icp()
    {
        const auto source = makeVolume();
        const auto target = makeVolume(0.035f, -0.029f, 0.026f);
        Cloud aligned;
        std::array<float, 16> transform{};
        double fitness = 0;
        require(cloudAlignIcp(&source, &target, &aligned, 50, 0.15, 1e-6, nullptr, transform.data(), &fitness) == 1,
            "ICP did not converge");
        checkTranslation(transform);
        require(aligned.size() == source.size() && fitness < 1e-6, "ICP fitness is too high");
        require(cloudAlignIcp(&source, &target, &aligned, 50, 0.001, 1e-6, nullptr, transform.data(), &fitness) == 0,
            "ICP should report nonconvergence when the correspondence cutoff excludes all points");
    }

    void prerejectiveRegistration()
    {
        Cloud source;
        Cloud target;
        Cloud partial;
        // An asymmetric relief rotated 90 degrees about Z and translated (.20, -.13, .85).
        for (int i = -16; i <= 16; ++i)
            for (int j = -14; j <= 14; ++j)
            {
                const double x = .01 * (i + .2 + .04 * std::cos(i + j));
                const double y = .01 * (j + .3 + .05 * std::sin(i - j));
                const double z = 1 + .02 * std::sin(32 * x + 11 * y) + .013 * std::cos(47 * y - 9 * x)
                    + .01 * std::sin(90 * x * y + 17 * x);
                const double noise = .00015 * std::sin(2 * i + 3 * j);
                source.emplace_back(x, y, z);
                target.emplace_back(.20 - y, x - .13, .85 + z + noise);
                if (i <= -12)
                    partial.push_back(target.back());
            }
        std::reverse(target.begin(), target.end());

        auto align = [](const Cloud& input, const Cloud& destination, Cloud& aligned,
            std::array<float, 16>& transform, double& fitness)
        {
            return cloudAlignPrerejective(&input, &destination, &aligned, .030, .065, .020, 3000, 3, 3, .90f, .80f,
                transform.data(), &fitness);
        };
        auto checkPose = [](const std::array<float, 16>& transform, double angle_tolerance, double translation_tolerance)
        {
            // The trace of R_expected^T * R determines the angular error of the row-major rotation.
            const double angle_cosine = (transform[4] - transform[1] + transform[10] - 1.0) * .5;
            require(angle_cosine > std::cos(angle_tolerance), "Unexpected source-to-target rotation");
            require(std::hypot(transform[3] - .20, transform[7] + .13, transform[11] - .85) < translation_tolerance,
                "Unexpected source-to-target translation");
            require(near(transform[12], 0) && near(transform[13], 0) && near(transform[14], 0) &&
                near(transform[15], 1), "Expected a homogeneous row-major transform");
        };

        Cloud aligned;
        std::array<float, 16> coarse_transform{};
        std::array<float, 16> refined_transform{};
        double fitness = -1;
        require(cloudAlignIcp(&source, &target, &aligned, 50, .022, 1e-6, nullptr,
            refined_transform.data(), &fitness) == 0, "ICP without a guess should fail for this initial displacement");

        const int coarse_status = align(source, target, aligned, coarse_transform, fitness);
        require(coarse_status == 1, ("Prerejective registration did not converge, status " +
            std::to_string(coarse_status)).c_str());
        checkPose(coarse_transform, .08, .05);
        require(aligned.size() == source.size() && fitness >= 0 && fitness < .0004, "Unexpected coarse alignment fitness");

        require(cloudAlignIcp(&source, &target, &aligned, 50, .022, 1e-6, coarse_transform.data(),
            refined_transform.data(), &fitness) == 1, "ICP did not converge with the coarse transform");
        checkPose(refined_transform, .01, .002);
        require(aligned.size() == source.size() && fitness >= 0 && fitness < 5e-7, "Unexpected refined alignment fitness");
        require(std::equal(aligned.begin(), aligned.end(), target.rbegin(), [](const auto& actual, const auto& expected)
        {
            return (actual.getVector3fMap() - expected.getVector3fMap()).squaredNorm() < 4e-6f;
        }), "The refined cloud does not match the source points in the target frame");

        Cloud sentinel;
        sentinel.emplace_back(8, -5, 12);
        auto checkFailure = [&](const Cloud& input, const Cloud& destination, const char* message)
        {
            coarse_transform.fill(42);
            fitness = -1;
            require(align(input, destination, sentinel, coarse_transform, fitness) == 0, message);
            const std::array<float, 16> identity = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
            require(coarse_transform == identity && std::isinf(fitness) && fitness > 0,
                "Nonconvergence should return identity and positive infinite fitness");
            require(sentinel.size() == 1 && sentinel[0].x == 8 && sentinel[0].y == -5 && sentinel[0].z == 12,
                "Nonconvergence modified the destination cloud");
        };

        // The partial target retains only 5 of 33 source columns at the true pose.
        checkFailure(source, partial, "Insufficient overlap must report nonconvergence");

        // The congruent sparse clouds have no neighbors within the feature or normal radii.
        Cloud sparse;
        sparse.emplace_back(0, 0, 0);
        sparse.emplace_back(1, 0, 0);
        sparse.emplace_back(0, 2, 0);
        sparse.emplace_back(0, 0, 3);
        Cloud sparse_target;
        for (const auto& point : sparse)
            sparse_target.emplace_back(point.x + 3, point.y - 2, point.z + 1);
        checkFailure(sparse, sparse_target, "Clouds without usable FPFH descriptors must report nonconvergence");

        require(cloudAlignPrerejective(&source, &target, &sentinel, .030, .065, .020, 3000, 2, 3, .90f, .80f,
            coarse_transform.data(), &fitness) == invalid_argument, "A two-point rigid pose sample must be rejected");
    }

    using PointNormalCloud = pcl::PointCloud<pcl::PointNormal>;
    using RowMajorPose = Eigen::Matrix<float, 4, 4, Eigen::RowMajor>;

    PointNormalCloud makeRegistrationCloud()
    {
        PointNormalCloud result;
        for (const auto& point : makeVolume())
        {
            const float curvature = .010f + .002f * static_cast<float>(result.size() % 5);
            result.emplace_back(point.x, point.y, point.z, 0, .6f, .8f, curvature);
        }
        return result;
    }

    RowMajorPose registrationPose(const Eigen::Vector3f& axis, float angle, const Eigen::Vector3f& translation)
    {
        RowMajorPose pose = RowMajorPose::Identity();
        pose.topLeftCorner<3, 3>() = Eigen::AngleAxisf(angle, axis).toRotationMatrix();
        pose.topRightCorner<3, 1>() = translation;
        return pose;
    }

    void icpSingleIteration()
    {
        auto source = makeVolume();
        const auto base_count = source.size();
        // Nearby pairs share a correspondence on the first step and separate as the pose improves.
        for (std::size_t i = 0; i < base_count; i += 7)
        {
            const auto point = source[i];
            source.emplace_back(point.x + .04f, point.y, point.z);
        }
        const auto raw_source = source;
        const auto expected = registrationPose(Eigen::Vector3f::UnitZ(), .015f, { .06f, -.01f, .025f });
        Cloud target;
        require(cloudTransform(&raw_source, &target, expected.data()) == 0, "Could not create the ICP target");

        RowMajorPose cumulative = RowMajorPose::Identity();
        Cloud aligned;
        double first_fitness = 0;
        double fitness = 0;
        for (int step = 0; step < 3; ++step)
        {
            RowMajorPose next_pose;
            require(cloudAlignIcp(&source, &target, &aligned, 1, .11, 1e-6, cumulative.data(),
                next_pose.data(), &fitness) == 1, "Single ICP iteration did not produce a pose");
            require(source.size() == raw_source.size() && aligned.size() == raw_source.size(),
                "The ICP step changed the source or output point count");
            for (std::size_t i = 0; i < raw_source.size(); ++i)
            {
                const Eigen::Vector3f raw_point = raw_source[i].getVector3fMap();
                require(source[i].getVector3fMap().isApprox(raw_point, 0), "The ICP step changed the raw source");
                const Eigen::Vector3f expected_point = next_pose.topLeftCorner<3, 3>() * raw_point
                    + next_pose.topRightCorner<3, 1>();
                require((aligned[i].getVector3fMap() - expected_point).norm() < .0001f,
                    "The ICP output must apply its cumulative pose once to the raw source");
            }
            if (step == 0)
                first_fitness = fitness;
            cumulative = next_pose;
        }
        require(first_fitness > 1e-6 && fitness < 1e-8, "Successive one-iteration ICP steps should refine the fit");
        require((cumulative - expected).cwiseAbs().maxCoeff() < .0005f,
            "Successive ICP steps should recover the known source-to-target pose");
    }

    PointNormalCloud transformRegistrationCloud(const PointNormalCloud& input, const RowMajorPose& pose)
    {
        PointNormalCloud result = input;
        for (auto& point : result)
        {
            point.getVector3fMap() = (pose.topLeftCorner<3, 3>() * point.getVector3fMap() +
                pose.topRightCorner<3, 1>()).eval();
            point.getNormalVector3fMap() = (pose.topLeftCorner<3, 3>() * point.getNormalVector3fMap()).eval();
        }
        return result;
    }

    void checkRegistrationCloud(const PointNormalCloud& actual, const PointNormalCloud& expected)
    {
        require(actual.size() == expected.size() && std::equal(actual.begin(), actual.end(), expected.begin(),
            [](const auto& point, const auto& reference)
            {
                return (point.getVector3fMap() - reference.getVector3fMap()).norm() < .001f &&
                    (point.getNormalVector3fMap() - reference.getNormalVector3fMap()).norm() < .001f &&
                    point.curvature == reference.curvature;
            }), "Expected corresponding XYZ, rotated normals and preserved curvature");
    }

    void icpNonLinear()
    {
        const auto source = makeRegistrationCloud();
        const auto expected_pose = registrationPose(Eigen::Vector3f::UnitZ(), .018f, { .036f, -.026f, .016f });
        const auto expected_cloud = transformRegistrationCloud(source, expected_pose);
        auto target = source;
        // The decoy matches every original XYZ position and has distinct curvature.
        for (auto& point : target)
            point.curvature += .13f;
        target += expected_cloud;

        PointNormalCloud aligned;
        RowMajorPose pose;
        double fitness = -1;
        require(cloudAlignIcpNonLinear(&source, &target, &aligned, 50, .11, 1e-9, 0, nullptr,
            pose.data(), &fitness) == 1 && pose.isApprox(RowMajorPose::Identity(), .0003f),
            "Zero curvature weight should match the spatially coincident decoy");
        checkRegistrationCloud(aligned, source);

        RowMajorPose guess = expected_pose;
        guess(0, 3) -= .028f;
        guess(1, 3) += .016f;
        require(cloudAlignIcpNonLinear(&source, &target, &aligned, 50, .11, 1e-9, 2, guess.data(),
            pose.data(), &fitness) == 1, "Weighted nonlinear ICP did not converge");
        const float pose_error = (pose - expected_pose).cwiseAbs().maxCoeff();
        const bool accurate_pose = pose_error < .0005f && fitness >= 0 && fitness < 1e-7;
        if (!accurate_pose)
            std::cerr << "Weighted ICP pose error " << pose_error << ", fitness " << fitness
                      << "\nExpected pose\n" << expected_pose << "\nActual pose\n" << pose << '\n';
        require(accurate_pose,
            "Curvature weight should select the transformed copy and recover the source-to-target pose");
        checkRegistrationCloud(aligned, expected_cloud);

        PointNormalCloud sentinel;
        sentinel.emplace_back(15, 16, 17);
        pose.setConstant(42);
        require(cloudAlignIcpNonLinear(&source, &target, &sentinel, 1, .11, 1e-9, 2, guess.data(),
            pose.data(), &fitness) == 0 && pose.isIdentity() && std::isinf(fitness) && fitness > 0,
            "An exhausted iteration budget should report an unusable displacement");
        require(sentinel.size() == 1 && sentinel[0].x == 15 && sentinel[0].y == 16 && sentinel[0].z == 17,
            "An exhausted iteration budget modified the caller's output");
        require(cloudAlignIcpNonLinear(&source, &target, &sentinel, 50, .11, 1e-9, -1, nullptr,
            pose.data(), &fitness) == invalid_argument, "Negative curvature weight should be rejected");
        auto invalid_curvature = source;
        invalid_curvature.front().curvature = std::numeric_limits<float>::quiet_NaN();
        require(cloudAlignIcpNonLinear(&invalid_curvature, &target, &sentinel, 50, .11, 1e-9, 2, nullptr,
            pose.data(), &fitness) == invalid_argument, "Weighted registration requires finite curvature");
        require(sentinel.size() == 1 && sentinel[0].x == 15 && sentinel[0].y == 16 && sentinel[0].z == 17,
            "Invalid nonlinear ICP modified the caller's output");
        require(cloudAlignIcpNonLinear(&invalid_curvature, &target, &aligned, 50, .11, 1e-9, 0, nullptr,
            pose.data(), &fitness) == 1 && pose.isIdentity() && std::isnan(aligned.front().curvature),
            "Zero curvature weight should ignore unavailable curvature and preserve it in the output");
    }

    void incrementalRegistration()
    {
        const auto first = makeRegistrationCloud();
        const auto pose1_to_first = registrationPose(Eigen::Vector3f::UnitZ(), .04f, { .055f, -.035f, .022f });
        const auto pose2_to_1 = registrationPose(Eigen::Vector3f::UnitX(), .065f, { -.020f, .036f, .043f });
        const RowMajorPose pose2_to_first = pose1_to_first * pose2_to_1;
        require((pose2_to_first - pose2_to_1 * pose1_to_first).cwiseAbs().maxCoeff() > .002f,
            "Fixture should distinguish the order of pose composition");

        auto second = transformRegistrationCloud(first, pose1_to_first.inverse());
        const auto third = transformRegistrationCloud(first, pose2_to_first.inverse());
        const auto unrelated = transformRegistrationCloud(first,
            registrationPose(Eigen::Vector3f::UnitX(), 0, { 8, 0, 0 }));
        std::unique_ptr<pcl_csharp::IncrementalRegistrationState, decltype(&cloudDeleteIncrementalRegistration)>
            state(cloudCreateIncrementalRegistration(), cloudDeleteIncrementalRegistration);
        require(state != nullptr, "Could not create incremental registration state");

        PointNormalCloud aligned;
        RowMajorPose pose;
        double fitness = -1;
        auto add = [&](const PointNormalCloud& frame, PointNormalCloud& output, double distance,
            const float* guess = nullptr)
        {
            return cloudRegisterIncrementalFrame(state.get(), &frame, &output, 50, distance, 1e-9, .3f,
                guess, pose.data(), &fitness);
        };
        require(add(first, aligned, .125, pose1_to_first.data()) == 1 && pose.isIdentity() && fitness == 0,
            "First frame must establish the origin at identity");
        checkRegistrationCloud(aligned, first);
        require(add(second, second, .125) == 1 && (pose - pose1_to_first).cwiseAbs().maxCoeff() < .0005f,
            "Second frame must map current coordinates into the first frame");
        checkRegistrationCloud(second, first);

        const RowMajorPose saved_pose = pose;
        second.clear();
        PointNormalCloud sentinel;
        sentinel.emplace_back(15, 16, 17);
        require(add(unrelated, sentinel, .125) == 0 && (pose.array() == saved_pose.array()).all() &&
            std::isinf(fitness) && fitness > 0, "Rejected frame changed the accumulated pose");
        require(sentinel.size() == 1 && sentinel[0].x == 15 && sentinel[0].y == 16 && sentinel[0].z == 17,
            "Rejected frame modified the caller's output");

        RowMajorPose guess = pose2_to_1;
        guess(0, 3) += .003f;
        RowMajorPose direct_pose;
        require(cloudAlignIcpNonLinear(&third, &first, &sentinel, 50, .012, 1e-9, .3f, guess.data(),
            direct_pose.data(), &fitness) == 0 && direct_pose.isIdentity() && std::isinf(fitness) && fitness > 0,
            "The relative guess must be unusable when targeting the first frame directly");
        require(add(third, aligned, .012, guess.data()) == 1,
            "Third frame should use the last accepted frame after a failed submission");
        const float pose_error = (pose - pose2_to_first).cwiseAbs().maxCoeff();
        const bool accurate_pose = pose_error < .0008f && fitness >= 0 && fitness < 3e-7;
        if (!accurate_pose)
            std::cerr << "Incremental pose error " << pose_error << ", fitness " << fitness
                      << "\nExpected pose\n" << pose2_to_first << "\nActual pose\n" << pose << '\n';
        require(accurate_pose,
            "Expected current-to-first pose equal to previous-to-first times current-to-previous");
        checkRegistrationCloud(aligned, first);
    }

    void gicp()
    {
        auto source = makeVolume();
        auto target = makeVolume(0.035f, -0.029f, 0.026f);
        // The native point-cloud API can populate the point vector without setting its dimensions.
        source.width = source.height = target.width = target.height = 0;
        Cloud aligned;
        std::array<float, 16> transform{};
        double fitness = 0;
        require(cloudAlignGicp(&source, &target, &aligned, 50, 0.15, 1e-6, 20, nullptr, transform.data(), &fitness) == 1,
            "GICP must converge for clouds with missing dimensions");
        checkTranslation(transform);
        require(aligned.size() == source.size() && fitness < 1e-5, "GICP fitness is too high");
        require(source.width == 0 && target.width == 0, "GICP modified input dimensions");
    }

    void ndt()
    {
        const auto source = makeVolume();
        const auto target = makeVolume(0.035f, -0.029f, 0.026f);
        const std::array<float, 16> guess = {
            1, 0, 0, 0.035f,
            0, 1, 0, -0.029f,
            0, 0, 1, 0.026f,
            0, 0, 0, 1
        };
        Cloud aligned;
        std::array<float, 16> transform{};
        double fitness = 0;
        require(cloudAlignNdt(&source, &target, &aligned, 50, 0.5f, 0.1, 0.01,
            guess.data(), transform.data(), &fitness) == 1, "NDT did not converge");
        require(aligned.size() == source.size() && fitness < 0.005, "NDT fitness is too high");
    }

    void invalidInput()
    {
        Cloud input;
        input.emplace_back(1, 2, 3);
        Cloud output = input;
        const int outside = 1;
        const int count = 1;
        float short_buffer = 123.0f;
        require(cloudRemoveNonFinite(nullptr, &output) == invalid_argument, "Expected null input to be rejected");
        require(cloudExtractIndices(&input, &output, &outside, count, 0) == invalid_argument,
            "Expected an out-of-range index to be rejected");
        require(cloudProjectOnPlane(&input, &output, 0, 0, 0, 1) == invalid_argument, "Expected a degenerate plane to be rejected");
        require(output.size() == 1 && output[0].z == 3, "Invalid calls modified the destination cloud");
        require(cloudEstimateNormals(&input, 1, &short_buffer, 0) == invalid_argument,
            "Expected a mismatched output buffer capacity to be rejected");
        require(short_buffer == 123.0f, "Invalid normal result overwrote the caller's buffer");
    }


    void transform()
    {
        Cloud input = makeVolume();
        Cloud output;

        float identity[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
        require(cloudTransform(&input, &output, identity) == 0, "Identity transform failed");
        require(output.size() == input.size(), "Identity transform changed the point count");
        for (std::size_t i = 0; i < input.size(); ++i)
        {
            require(near(output[i].x, input[i].x) && near(output[i].y, input[i].y) && near(output[i].z, input[i].z),
                "Identity transform changed coordinates");
        }

        float translate[16] = {1,0,0,5, 0,1,0,-2, 0,0,1,0.5f, 0,0,0,1};
        require(cloudTransform(&input, &output, translate) == 0, "Translation transform failed");
        require(near(output[0].x, input[0].x + 5) && near(output[0].y, input[0].y - 2) && near(output[0].z, input[0].z + 0.5),
            "Translation transform produced wrong coordinates");

        float invalid[16] = {};
        invalid[0] = std::numeric_limits<float>::quiet_NaN();
        require(cloudTransform(&input, &output, invalid) == invalid_argument, "Expected a non-finite matrix to be rejected");
        require(cloudTransform(nullptr, &output, identity) == invalid_argument, "Expected a null input to be rejected");
    }

    void concatenate()
    {
        Cloud first = makeVolume();
        Cloud second = makeVolume(10, 0, 0);
        Cloud output;
        require(cloudConcatenate(&first, &second, &output) == 0, "Concatenate failed");
        require(output.size() == first.size() + second.size(), "Concatenate produced the wrong size");
        require(near(output[0].x, first[0].x), "Concatenate order mismatch");
        require(near(output[first.size()].x, second[0].x), "Concatenate second half mismatch");
        require(cloudConcatenate(nullptr, &second, &output) == invalid_argument, "Expected a null input to be rejected");
    }

    void roundModels()
    {
        Cloud xy, tilted, cone;
        pcl::PointCloud<pcl::Normal> normals;
        constexpr double angle = 0.4;
        for (int i = 0; i < 96; ++i)
        {
            const double theta = 6.283185307179586 * i / 96;
            const float x = static_cast<float>(std::cos(theta)), y = static_cast<float>(std::sin(theta));
            xy.emplace_back(2 + x, -1 + y, float(i));
            tilted.emplace_back(x, 0.8f * y, 1 + 0.6f * y);
            const float h = 1 + (i % 4) * .25f;
            const float r = h * static_cast<float>(std::tan(angle));
            cone.emplace_back(r * x, r * y, h);
            const float c = static_cast<float>(std::cos(angle));
            normals.emplace_back(c * x, c * y, -static_cast<float>(std::sin(angle)));
        }
        xy.emplace_back(10, 10, 0);
        tilted.emplace_back(10, 10, 10);
        float coeff[7]{};
        int ids[97]{};
        auto circle = [&](Cloud& cloud, int model, double lo, double hi) {
            return cloudFitConsensusModelWithLimits(&cloud, model, .005, 200, lo, hi, 1,
                coeff, model == 5 ? 3 : 7, ids, int(cloud.size()));
        };
        require(circle(xy, 5, .9, 1.1) == 96 && std::abs(coeff[0] - 2) < .001 &&
                std::abs(coeff[1] + 1) < .001 && std::abs(coeff[2] - 1) < .001, "XY projection or radius");
        require(circle(tilted, 6, .9, 1.1) == 96 && std::abs(coeff[2] - 1) < .001 &&
                std::abs(coeff[3] - 1) < .001 && std::abs(std::abs(coeff[6]) - .8) < .001, "Tilted circle");
        require(circle(xy, 5, 2, 1) == invalid_argument, "Reversed radii");
        xy.resize(96);
        require(circle(xy, 5, 0, .1) == 0, "Radius restriction");
        Cloud line;
        for (int i = 0; i < 6; ++i) line.emplace_back(float(i), 0, 0);
        require(circle(line, 6, 0, 10) == 0, "Collinear circle");
        auto fit = [&](double lo, double hi) {
            return cloudFitModelFromNormals(&cone, &normals, 7, .01, 300, .05, lo, hi, 1, coeff, 7, ids, 96);
        };
        require(fit(.3, .5) == 96 && std::abs(coeff[6] - angle) < .001 &&
                std::abs(coeff[2]) < .001 && std::abs(coeff[5]) > .99, "Cone half-angle or axis");
        require(fit(.7, .9) == 0 && fit(.1, 2) == invalid_argument, "Cone angle limits");
    }

    void subsetSearch()
    {
        Cloud cloud;
        for (float x : {0.f, 3.f, 1.f, 8.f, 2.f, 1.f}) cloud.emplace_back(x, 0, 0);
        int rows[] = {4, 2, 5, 1, 4};
        std::unique_ptr<void, decltype(&kdTreeIndexDestroy)> kd(kdTreeIndexCreateSubset(&cloud, rows, 5), kdTreeIndexDestroy);
        std::unique_ptr<void, decltype(&octreeIndexDestroy)> oct(octreeIndexCreateSubset(&cloud, .5f, rows, 5), octreeIndexDestroy);
        require(kd && oct, "Subset index creation");
        rows[0] = 99;
        require(!kdTreeIndexCreateSubset(&cloud, rows, 5) && !octreeIndexCreateSubset(&cloud, .5f, rows, 0),
                "Invalid subset");
        cloud.clear();
        int ids[6]{};
        float d[6]{};
        for (bool useKd : {true, false})
        {
            int n = useKd ? kdTreeIndexNearestKSearch(kd.get(), 0, 0, 0, 6, ids, d)
                          : octreeIndexNearestKSearch(oct.get(), 0, 0, 0, 6, ids, d);
            require(n == 4 && ids[2] == 4 && d[2] == 4 && ids[3] == 1 && d[3] == 9, "Subset KNN");
            n = useKd ? kdTreeIndexRadiusSearch(kd.get(), 0, 0, 0, 1.5f, 6, ids, d)
                      : octreeIndexRadiusSearch(oct.get(), 0, 0, 0, 1.5f, 6, ids, d);
            require(n == 2, "Subset radius count");
            std::sort(ids, ids + n);
            require(n == 2 && ids[0] == 2 && ids[1] == 5, "Subset radius");
        }
        require(octreeIndexVoxelSearch(oct.get(), 1, 0, 0, nullptr, 0) == 2 &&
                octreeIndexVoxelSearch(oct.get(), 1, 0, 0, ids, 6) == 2 && ids[0] == 2 && ids[1] == 5,
                "Voxel query must return all original indices");
        require(octreeIndexVoxelSearch(oct.get(), 101, 0, 0, ids, 6) == 0, "Outside octree");
    }

    void shotMatching()
    {
        auto input = makePlane(true);
        pcl::PointCloud<pcl::Normal> normals;
        normals.resize(input.size());
        for (auto& normal : normals) normal.getNormalVector3fMap() = Eigen::Vector3f::UnitZ();
        const int indices[] = { 32, 9, 24 };
        float frames[3 * 9], shot[3 * 352];
        require(cloudComputeKeypointFeatures(&input, &normals, 0.55, indices, 3, frames, shot) == 0,
            "Indexed BOARD and SHOT failed");
        for (int i = 0; i < 3; ++i)
        {
            double norm = 0;
            for (int j = 0; j < 352; ++j) norm += shot[i * 352 + j] * shot[i * 352 + j];
            require(std::isfinite(frames[9 * i]) && near(norm, 1), "SHOT did not search the full surface");
        }
        int invalid = static_cast<int>(input.size());
        require(cloudComputeKeypointFeatures(&input, &normals, 0.55, &invalid, 1, frames, shot) == invalid_argument,
            "Invalid keypoint accepted");

        float model[3 * 352]{}, scene[4 * 352]{}, distances[4]{};
        int modelRows[4]{}, sceneRows[4]{};
        model[352] = scene[352] = 0.75f;
        model[2 * 352 - 1] = std::numeric_limits<float>::quiet_NaN();
        model[2 * 352] = scene[3 * 352] = 1;
        scene[2 * 352] = 0.5f;
        scene[4 * 352 - 1] = std::numeric_limits<float>::infinity();
        require(cloudMatchShot352(model, 3, scene, 4, 0.25, modelRows, sceneRows, distances) == 1 &&
            modelRows[0] == 2 && sceneRows[0] == 1 && near(distances[0], 0.0625),
            "SHOT row mapping, invalid rows or strict squared threshold");
        require(cloudMatchShot352(model, 2, scene, 4, 0.25, modelRows, sceneRows, distances) == 0,
            "Invalid model descriptors should produce no matches");
    }

    void hypotheses()
    {
        Cloud target, wrong;
        for (int i = 0; i < 20; ++i)
            for (int j = 0; j < 20; ++j)
            {
                target.emplace_back(i * 0.01f, j * 0.01f, 1.f);
                wrong.emplace_back(i * 0.01f + 0.4f, j * 0.01f, 1.f);
            }
        const Cloud* models[] = { &wrong, &target };
        unsigned char mask[] = { 1, 0 };
        auto verify = [&](float radius, int clutter) {
            return cloudVerifyHypotheses(&target, models, 2, 0.005f, 0.01f, radius, 0.01f, 0,
                1, 0.03f, 5, clutter, 0.01f, mask);
        };
        for (int clutter : { 0, 1 })
        {
            require(verify(0.04f, clutter) == 0 && mask[0] == 0 && mask[1] == 1,
                "GHV must accept the aligned plane and reject the displaced plane");
            std::fill_n(mask, 2, 2);
        }
        Cloud partial = target;
        for (auto& point : partial)
            if (point.x > .14f) point.getVector3fMap() *= .8f;
        require(cloudVerifyHypotheses(&partial, models, 2, 0.005f, 0.01f, 0.04f, 0.01f, 1,
            1, 0.03f, 5, 1, 0.01f, mask) == 0 && mask[0] == 0 && mask[1] == 1,
            "GHV must retain a partially occluded plane");
        require(verify(.001f, 1) == invalid_argument, "GHV accepted a scene without valid normals");
        require(verify(0, 1) == invalid_argument, "GHV invalid normal radius");
        models[1] = nullptr;
        require(verify(0.04f, 1) == invalid_argument, "GHV accepted a missing candidate");
    }

    void octreeCompression()
    {
        using Owner = std::unique_ptr<void, decltype(&octreeCodecDestroy)>;
        require(!octreeCodecCreate(3, 0), "Unknown compression profile");
        Owner encoder(octreeCodecCreate(1, 0), octreeCodecDestroy);
        Owner decoder(octreeCodecCreate(1, 1), octreeCodecDestroy);
        require(encoder && decoder, "Codec allocation");
        Cloud input = makePlane(), output;
        auto encode = [&](bool expectKey) {
            const char* data = nullptr;
            int key = -1;
            const int count = octreeCodecEncode(encoder.get(), &input, 0, &data, &key);
            require(count > 0 && data && key == int(expectKey), "Unexpected frame type");
            return std::vector<char>(data, data + count);
        };
        auto decode = [&](const std::vector<char>& frame) {
            return octreeCodecDecode(decoder.get(), frame.data(), static_cast<int>(frame.size()), &output, 0);
        };
        const auto first = encode(true);
        input[10].z += .02f;
        const auto second = encode(false);
        input[12].z += .03f;
        const auto third = encode(false);
        require(decode(second) == invalid_argument && output.empty(), "Missing key frame");
        require(decode(first) == 0 && output.size() == input.size(), "Decode XYZ key frame");
        const auto original = output;
        for (int n : {0, 1, 25, static_cast<int>(second.size()) - 1})
            require(octreeCodecDecode(decoder.get(), second.data(), n, &output, 0) == invalid_argument,
                    "Truncated data");
        auto damaged = second;
        damaged[damaged.size() / 2] ^= 1;
        require(decode(damaged) == invalid_argument && decode(third) == invalid_argument, "Corruption or dropped frame");
        require(output.size() == original.size() && output[0].x == original[0].x, "Rejected frame changed output");
        require(decode(second) == 0 && decode(third) == 0, "Valid retry after bad data");
        for (const auto& p : input)
            require(std::any_of(output.begin(), output.end(), [&](const auto& q) {
                return (p.getVector3fMap() - q.getVector3fMap()).norm() < .005;
            }), "Predicted XYZ point exceeded tolerance");
        octreeCodecReset(decoder.get());
        require(decode(third) == invalid_argument, "Reset retained prediction history");
        octreeCodecReset(encoder.get());
        require(decode(encode(true)) == 0, "Resume from key frame");

        pcl::PointCloud<pcl::PointXYZRGBA> colors, restored;
        pcl::PointXYZRGBA p;
        p.x = .125f; p.y = -.25f; p.z = .5f;
        p.r = 237; p.g = 113; p.b = 42; p.a = 7;
        colors.push_back(p);
        const char* data = nullptr;
        int key = 0;
        const int length = octreeCodecEncode(encoder.get(), &colors, 1, &data, &key);
        require(length > 0 && key == 1, "Changing point type needs a key frame");
        require(octreeCodecDecode(decoder.get(), data, length, &output, 0) == invalid_argument, "Mismatched cloud type");
        require(octreeCodecDecode(decoder.get(), data, length, &restored, 1) == 0 && restored.size() == 1,
                "Decode RGBA");
        const auto& q = restored[0];
        require(std::abs(q.r - p.r) <= 7 && std::abs(q.g - p.g) <= 7 && std::abs(q.b - p.b) <= 7 && q.a == 255,
                "RGB precision or alpha");
        input.clear();
        require(octreeCodecEncode(encoder.get(), &input, 0, &data, &key) == invalid_argument && !data,
                "Empty frame");
    }

    void octreeChange()
    {
        require(!octreeChangeCreate(0), "Accepted zero resolution");
        std::unique_ptr<void, decltype(&octreeChangeDestroy)> detector(octreeChangeCreate(1.0), octreeChangeDestroy);
        require(detector != nullptr, "Change detector creation failed");
        Cloud frame;
        int output[8]{};
        auto update = [&](int minimum = 1) {
            return octreeChangeUpdate(detector.get(), &frame, minimum, output, 8);
        };
        frame.emplace_back(.1f, .1f, .1f);
        require(update() == 0 && update() == 0, "Baseline or identical frame reported changes");
        frame[0].x = .9f;
        require(update() == 0, "Within-voxel motion reported a change");
        frame.emplace_back(-2.1f, 0, 0);
        frame.emplace_back(9.2f, 0, 0);
        frame.emplace_back(-2.4f, 0, 0);
        require(octreeChangeUpdate(detector.get(), &frame, 1, output, 3) == invalid_argument,
                "Small buffer must not advance the baseline");
        require(update(2) == 2 && output[0] == 1 && output[1] == 3, "Growth or voxel threshold failed");
        require(update() == 0, "Threshold must not filter the next baseline");
        frame[0].x = std::numeric_limits<float>::quiet_NaN();
        require(update() == invalid_argument, "Nonfinite frame accepted");
        frame[0].x = .2f;
        require(update() == 0, "Invalid frame replaced baseline");
        frame.clear();
        require(update() == 0, "Empty frame");
        frame.emplace_back(0, 0, 0);
        require(update() == 1 && output[0] == 0, "Reoccupied voxel not detected");
        require(octreeChangeReset(detector.get()) == 0, "Reset failed");
        frame[0].x = 4;
        require(update() == 0, "Reset did not clear previous frame");
    }

    void searchIndex()
    {
        Cloud cloud = makeVolume();
        void* index = kdTreeIndexCreate(&cloud);
        require(index != nullptr, "Failed to create the kd-tree index");

        int indices[3] = {};
        float distances[3] = {};
        const int found = kdTreeIndexNearestKSearch(index, 0.0f, 0.0f, 0.0f, 3, indices, distances);
        require(found == 3, "Kd-tree nearest search returned the wrong count");
        for (int i = 0; i < found; ++i)
        {
            require(indices[i] >= 0 && static_cast<std::size_t>(indices[i]) < cloud.size(), "Kd-tree index out of range");
        }

        const int capacity = static_cast<int>(cloud.size());
        std::vector<int> radius_indices(static_cast<std::size_t>(capacity));
        std::vector<float> radius_distances(static_cast<std::size_t>(capacity));
        const int radius_found = kdTreeIndexRadiusSearch(
            index, 0.0f, 0.0f, 0.0f, 1e6f, capacity, radius_indices.data(), radius_distances.data());
        require(radius_found == capacity, "Kd-tree radius search returned the wrong count");
        kdTreeIndexDestroy(index);

        void* octree = octreeIndexCreate(&cloud, 1.0f);
        require(octree != nullptr, "Failed to create the octree index");
        std::vector<int> voxel_indices(static_cast<std::size_t>(capacity));
        const int voxel_found = octreeIndexVoxelSearch(
            octree, 0.0f, 0.0f, 0.0f, voxel_indices.data(), capacity);
        require(voxel_found >= 1, "Octree voxel search returned no points");
        require(octreeIndexNearestKSearch(octree, 0.0f, 0.0f, 0.0f, 1, indices, distances) == 1,
            "Octree nearest search failed");
        octreeIndexDestroy(octree);

        require(kdTreeIndexNearestKSearch(nullptr, 0.0f, 0.0f, 0.0f, 1, indices, distances) == -1,
            "Expected a null index to be rejected");
    }


    void pcdFieldsFilters()
    {
        namespace fs = std::filesystem;
        const auto path = fs::temp_directory_path() / "pclcsharp_dynamic_filters.pcd";
        {
            std::ofstream out(path);
            out << "VERSION 0.7\nFIELDS x y z intensity distance sid\n"
                << "SIZE 4 4 4 4 4 4\nTYPE F F F F F F\nCOUNT 1 1 1 1 1 1\n"
                << "WIDTH 2\nHEIGHT 2\nVIEWPOINT 1 2 3 1 0 0 0\nPOINTS 4\nDATA ascii\n"
                << "0.25 0 0 10 2 101\n0.75 0 0 30 4 203\n-0.25 0 0 4 5 304\nnan 0 0 8 9 405\n";
        }
        using Owner = std::unique_ptr<void, decltype(&pcdFieldsDestroy)>;
        Owner input(pcdFieldsLoad(path.string().c_str()), pcdFieldsDestroy);
        fs::remove(path);
        require(input && pcdFieldsPointCount(input.get()) == 4, "Load dynamic fields");
        auto check = [](void* handle, const char* field, std::vector<float> expected) {
            std::vector<float> data(expected.size());
            const int bytes = static_cast<int>(data.size() * sizeof(float));
            require(pcdFieldsCopyField(handle, field, reinterpret_cast<unsigned char*>(data.data()), bytes) == bytes &&
                    data == expected, "Incorrect dynamic field values");
        };

        void* output = nullptr;
        const int rows[] = {2, 1, 2, 0};
        require(pcdFieldsExtractIndices(input.get(), rows, 4, 0, &output) == 0, "Extract rows");
        Owner selected(output, pcdFieldsDestroy);
        check(selected.get(), "sid", {304, 203, 101});
        require(pcdFieldsExtractIndices(input.get(), rows, 4, 1, &output) == 0, "Complement");
        Owner rest(output, pcdFieldsDestroy);
        check(rest.get(), "sid", {405});
        const int invalid = 4;
        require(pcdFieldsExtractIndices(input.get(), &invalid, 1, 0, &output) == invalid_argument && !output,
                "Out-of-range extraction");
        require(pcdFieldsVoxelDownSample(input.get(), 0, nullptr, 0, &output) == invalid_argument && !output,
                "Zero leaf size");
        const int x = 0;
        require(pcdFieldsVoxelDownSample(input.get(), 1, &x, 1, &output) == invalid_argument && !output,
                "XYZ must use centroids");
        require(pcdFieldsVoxelDownSample(input.get(), 1, nullptr, 0, &output) == 0, "Voxel filter");
        Owner reduced(output, pcdFieldsDestroy);
        require(pcdFieldsFieldCount(reduced.get()) == 6 && pcdFieldsPointCount(reduced.get()) == 2, "Voxel shape");
        check(reduced.get(), "x", {-.25f, .5f});
        check(reduced.get(), "distance", {5, 3});
        check(reduced.get(), "intensity", {4, 20});
        check(reduced.get(), "sid", {304, 101});
        const int distance = 4;
        require(pcdFieldsVoxelDownSample(selected.get(), 1, &distance, 1, &output) == 0, "Chained voxel filter");
        Owner kept(output, pcdFieldsDestroy);
        check(kept.get(), "distance", {5, 4});
        check(kept.get(), "sid", {304, 203});
        check(input.get(), "sid", {101, 203, 304, 405});
        input.reset();
        require(pcdFieldsSave(reduced.get(), path.string().c_str(), 1) == 0, "Save dynamic fields");
        Owner loaded(pcdFieldsLoad(path.string().c_str()), pcdFieldsDestroy);
        fs::remove(path);
        check(loaded.get(), "intensity", {4, 20});
        check(loaded.get(), "distance", {5, 3});
        check(loaded.get(), "sid", {304, 101});
    }

    void pcdFieldsWrite()
    {
        namespace fs = std::filesystem;
        const fs::path source = fs::temp_directory_path() / "pclcsharp_fields_source.pcd";
        const fs::path saved = fs::temp_directory_path() / "pclcsharp_fields_saved.pcd";
        const fs::path removed = fs::temp_directory_path() / "pclcsharp_fields_removed.pcd";

        {
            std::ofstream out(source);
            out << "# .PCD v0.7 - Point Cloud Data file format\n"
                << "VERSION 0.7\n"
                << "FIELDS x y z intensity\n"
                << "SIZE 4 4 4 4\n"
                << "TYPE F F F F\n"
                << "COUNT 1 1 1 1\n"
                << "WIDTH 2\n"
                << "HEIGHT 1\n"
                << "VIEWPOINT 0 0 0 1 0 0 0\n"
                << "POINTS 2\n"
                << "DATA ascii\n"
                << "0 0 0 10\n"
                << "1 0 0 20\n";
        }

        void* fields = pcdFieldsLoad(source.string().c_str());
        require(fields != nullptr, "Failed to load the test PCD");
        require(pcdFieldsPointCount(fields) == 2, "Unexpected source point count");
        require(pcdFieldsFieldCount(fields) == 4, "Unexpected source field count");

        float labels[2] = {100.0f, 200.0f};
        require(pcdFieldsSetField(fields, "label",
            reinterpret_cast<const unsigned char*>(labels), static_cast<int>(sizeof(labels)),
            pcl::PCLPointField::FLOAT32, 1) == 0, "Failed to add a field");
        require(pcdFieldsSave(fields, saved.string().c_str(), 0) == 0, "Failed to save the PCD");

        void* reloaded = pcdFieldsLoad(saved.string().c_str());
        require(reloaded != nullptr, "Failed to reload the saved PCD");
        require(pcdFieldsFieldCount(reloaded) == 5, "The added field was not saved");

        float copied[2] = {};
        require(pcdFieldsCopyField(reloaded, "label",
            reinterpret_cast<unsigned char*>(copied), static_cast<int>(sizeof(copied))) ==
            static_cast<int>(sizeof(copied)), "Failed to read the added field");
        require(near(copied[0], 100.0) && near(copied[1], 200.0), "The added field values changed");
        pcdFieldsDestroy(reloaded);

        float updated[2] = {11.0f, 22.0f};
        require(pcdFieldsSetField(fields, "intensity",
            reinterpret_cast<const unsigned char*>(updated), static_cast<int>(sizeof(updated)),
            pcl::PCLPointField::FLOAT32, 1) == 0, "Failed to update intensity");
        require(pcdFieldsRemoveField(fields, "label") == 0, "Failed to remove the added field");
        require(pcdFieldsFieldCount(fields) == 4, "The field was not removed");
        require(pcdFieldsSave(fields, removed.string().c_str(), 0) == 0, "Failed to save after removal");
        pcdFieldsDestroy(fields);

        void* finalFields = pcdFieldsLoad(removed.string().c_str());
        require(finalFields != nullptr, "Failed to reload the final PCD");
        require(pcdFieldsFieldCount(finalFields) == 4, "The removed field came back");
        require(pcdFieldsCopyField(finalFields, "intensity",
            reinterpret_cast<unsigned char*>(copied), static_cast<int>(sizeof(copied))) ==
            static_cast<int>(sizeof(copied)), "Failed to read updated intensity");
        require(near(copied[0], 11.0) && near(copied[1], 22.0), "Updated intensity did not persist");
        pcdFieldsDestroy(finalFields);

        std::error_code error;
        fs::remove(source, error);
        fs::remove(saved, error);
        fs::remove(removed, error);
    }

    void typedFilters()
    {
        pcl::PointCloud<pcl::PointXYZI> intensity;
        for (int i = 0; i < 10; ++i)
        {
            pcl::PointXYZI point;
            point.x = i * 0.2f;
            point.y = 0.0f;
            point.z = 0.0f;
            point.intensity = 10.0f + i;
            intensity.push_back(point);
        }

        pcl::PointCloud<pcl::PointXYZI> downsampled;
        require(typedFilterVoxel(&intensity, &downsampled, 1, 0.5) == 0, "Typed voxel filter failed");
        require(!downsampled.empty() && downsampled.size() < intensity.size(), "Typed voxel filter produced an unexpected size");
        require(downsampled[0].intensity >= 10.0f, "Typed voxel filter lost intensity");

        pcl::PointCloud<pcl::PointXYZI> passed;
        require(typedFilterPassThrough(&intensity, &passed, 1, "x", 0.4, 1.2) == 0, "Typed pass-through failed");
        require(!passed.empty() && passed[0].intensity >= 10.0f, "Typed pass-through lost intensity");

        pcl::PointCloud<pcl::PointXYZRGB> rgb;
        pcl::PointXYZRGB red;
        red.x = 0.0f; red.y = 0.0f; red.z = 0.0f; red.r = 255; red.g = 0; red.b = 0;
        pcl::PointXYZRGB green;
        green.x = 1.0f; green.y = 0.0f; green.z = 0.0f; green.r = 0; green.g = 255; green.b = 0;
        rgb.push_back(red);
        rgb.push_back(green);

        pcl::PointCloud<pcl::PointXYZRGB> rgbCropped;
        require(typedFilterCropBox(&rgb, &rgbCropped, 2, 0.5f, -1.0f, -1.0f, 1.5f, 1.0f, 1.0f, 0) == 0,
            "Typed RGB crop failed");
        require(rgbCropped.size() == 1, "Typed RGB crop returned the wrong size");
        require(rgbCropped[0].g == 255 && rgbCropped[0].r == 0, "Typed RGB crop lost the color");

        pcl::PointCloud<pcl::PointNormal> pointNormals;
        pcl::PointNormal firstNormal;
        firstNormal.x = 0.0f; firstNormal.y = 0.0f; firstNormal.z = 0.0f;
        firstNormal.normal_x = 0.0f; firstNormal.normal_y = 0.0f; firstNormal.normal_z = 1.0f;
        firstNormal.curvature = 0.5f;
        pcl::PointNormal secondNormal;
        secondNormal.x = 1.0f; secondNormal.y = 0.0f; secondNormal.z = 0.0f;
        secondNormal.normal_x = 0.0f; secondNormal.normal_y = 1.0f; secondNormal.normal_z = 0.0f;
        secondNormal.curvature = 0.25f;
        pointNormals.push_back(firstNormal);
        pointNormals.push_back(secondNormal);

        pcl::PointCloud<pcl::PointNormal> pointNormalsCropped;
        require(typedFilterCropBox(&pointNormals, &pointNormalsCropped, 4,
            0.5f, -1.0f, -1.0f, 1.5f, 1.0f, 1.0f, 0) == 0, "Typed PointNormal crop failed");
        require(pointNormalsCropped.size() == 1, "Typed PointNormal crop returned the wrong size");
        require(near(pointNormalsCropped[0].normal_y, 1.0), "Typed PointNormal crop lost the normal");

        pcl::PointCloud<pcl::PointXYZRGBA> rgba;
        for (int i = 0; i < 5; ++i)
        {
            pcl::PointXYZRGBA point;
            point.x = i * 0.2f;
            point.y = 0.0f;
            point.z = 0.0f;
            point.r = 10;
            point.g = 20;
            point.b = 30;
            point.a = 128;
            rgba.push_back(point);
        }

        pcl::PointCloud<pcl::PointXYZRGBA> rgbaFiltered;
        require(typedFilterRadius(&rgba, &rgbaFiltered, 3, 1.0f, 1, 0) == 0, "Typed RGBA radius filter failed");
        require(!rgbaFiltered.empty() && rgbaFiltered[0].a == 128, "Typed RGBA filter lost alpha");

        pcl::PointCloud<pcl::PointXYZI> bilateral;
        require(typedFilterBilateral(&intensity, &bilateral, 1, 1.0, 0.1) == 0,
            "Typed bilateral filter failed");
        require(bilateral.size() == intensity.size(), "Typed bilateral filter changed the size");
        require(std::isfinite(bilateral[0].intensity), "Typed bilateral filter produced an invalid intensity");

        require(typedFilterBilateral(&intensity, &bilateral, 2, 1.0, 0.1) == invalid_argument,
            "Expected a non-XYZI cloud to be rejected by the bilateral filter");
        require(typedFilterVoxel(&intensity, &downsampled, 99, 0.5) == invalid_argument,
            "Expected an unknown point kind to be rejected");
    }

    void typedPointClouds()
    {
        void* first = createXyzI();
        void* second = createXyzI();
        void* output = createXyzI();
        require(first != nullptr && second != nullptr && output != nullptr, "Failed to create typed clouds");

        pushXyzI(first, 0.0, 0.0, 0.0, 10.0);
        pushXyzI(second, 1.0, 0.0, 0.0, 20.0);
        require(countXyzI(first) == 1 && countXyzI(second) == 1, "Typed push failed");

        require(concatenateXyzI(first, second, output) == 0, "Typed concatenation failed");
        require(countXyzI(output) == 2, "Typed concatenation produced the wrong size");

        double values[4] = {};
        getXyzI(output, 1, values);
        require(near(values[0], 1.0) && near(values[3], 20.0), "Typed concatenation lost fields");

        require(concatenateXyzI(nullptr, second, output) == pcl_csharp::invalid_argument,
            "Expected a null typed input to be rejected");

        deleteXyzI(first);
        deleteXyzI(second);
        deleteXyzI(output);
    }


    void conditionalFiltering()
    {
        pcl::PointCloud<pcl::PointXYZI> intensity;
        for (int i = 0; i < 5; ++i)
        {
            pcl::PointXYZI point;
            point.x = i * 0.2f;
            point.y = 0.0f;
            point.z = 0.0f;
            point.intensity = 10.0f + i;
            intensity.push_back(point);
        }

        void* intensityOver = conditionField(2, "intensity", pcl::ComparisonOps::GT, 11.0);
        void* xLimit = conditionField(2, "x", pcl::ComparisonOps::LT, 0.5);
        require(intensityOver != nullptr && xLimit != nullptr, "Failed to create field comparisons");

        void* both = conditionAnd(2, intensityOver, xLimit);
        require(both != nullptr, "Failed to create an AND condition");

        pcl::PointCloud<pcl::PointXYZI> andResult;
        require(conditionalRemoval(&intensity, &andResult, 2, both, 0) == 0, "Conditional removal failed");
        require(andResult.size() == 1, "AND condition returned the wrong size");
        require(near(andResult[0].intensity, 12.0), "AND condition lost the intensity field");

        void* either = conditionOr(2, intensityOver, xLimit);
        require(either != nullptr, "Failed to create an OR condition");
        pcl::PointCloud<pcl::PointXYZI> orResult;
        require(conditionalRemoval(&intensity, &orResult, 2, either, 0) == 0, "OR conditional removal failed");
        require(orResult.size() == 5, "OR condition returned the wrong size");

        pcl::PointCloud<pcl::PointXYZRGB> rgb;
        pcl::PointXYZRGB red;
        red.x = 0.0f; red.y = 0.0f; red.z = 0.0f; red.r = 255; red.g = 0; red.b = 0;
        pcl::PointXYZRGB green;
        green.x = 1.0f; green.y = 0.0f; green.z = 0.0f; green.r = 0; green.g = 255; green.b = 0;
        rgb.push_back(red);
        rgb.push_back(green);

        void* rgbX = conditionField(3, "x", pcl::ComparisonOps::LT, 0.5);
        require(rgbX != nullptr, "Failed to create an RGB field comparison");
        pcl::PointCloud<pcl::PointXYZRGB> rgbResult;
        require(conditionalRemoval(&rgb, &rgbResult, 3, rgbX, 0) == 0, "RGB conditional removal failed");
        require(rgbResult.size() == 1 && rgbResult[0].r == 255 && rgbResult[0].g == 0,
            "RGB condition lost the color field");

        pcl::PointCloud<pcl::PointNormal> pointNormals;
        pcl::PointNormal firstNormal;
        firstNormal.x = 0.0f; firstNormal.y = 0.0f; firstNormal.z = 0.0f;
        firstNormal.normal_x = 0.0f; firstNormal.normal_y = 0.0f; firstNormal.normal_z = 1.0f;
        firstNormal.curvature = 0.5f;
        pcl::PointNormal secondNormal;
        secondNormal.x = 1.0f; secondNormal.y = 0.0f; secondNormal.z = 0.0f;
        secondNormal.normal_x = 0.0f; secondNormal.normal_y = 1.0f; secondNormal.normal_z = 0.0f;
        secondNormal.curvature = 0.25f;
        pointNormals.push_back(firstNormal);
        pointNormals.push_back(secondNormal);

        void* vertical = conditionField(5, "normal_z", pcl::ComparisonOps::GT, 0.5);
        require(vertical != nullptr, "Failed to create a PointNormal field comparison");
        pcl::PointCloud<pcl::PointNormal> pointNormalResult;
        require(conditionalRemoval(&pointNormals, &pointNormalResult, 5, vertical, 0) == 0,
            "PointNormal conditional removal failed");
        require(pointNormalResult.size() == 1 && near(pointNormalResult[0].normal_z, 1.0),
            "PointNormal condition lost the normal");

        require(conditionField(3, "r", pcl::ComparisonOps::GT, 0.0) == nullptr,
            "Expected an unregistered RGB channel field to be rejected");
        require(conditionAnd(1, intensityOver, rgbX) == nullptr,
            "Expected mixed point-type conditions to be rejected");

        conditionDestroy(intensityOver);
        conditionDestroy(xLimit);
        conditionDestroy(both);
        conditionDestroy(either);
        conditionDestroy(rgbX);
        conditionDestroy(vertical);
    }


    void featureVariants()
    {
        Cloud plane;
        for (int x = 0; x < 7; ++x)
            for (int y = 0; y < 7; ++y)
                plane.emplace_back(x * 0.2f, y * 0.2f, 0.0f);

        std::vector<float> normalValues(plane.size() * 4);
        require(cloudEstimateNormals(&plane, 0.3, normalValues.data(), static_cast<int>(plane.size())) == 0,
            "Normal estimation failed");

        pcl::PointCloud<pcl::Normal> normals;
        for (std::size_t i = 0; i < plane.size(); ++i)
        {
            pcl::Normal normal;
            normal.normal_x = normalValues[i * 4];
            normal.normal_y = normalValues[i * 4 + 1];
            normal.normal_z = normalValues[i * 4 + 2];
            normal.curvature = normalValues[i * 4 + 3];
            normals.push_back(normal);
        }

        std::vector<float> board(plane.size() * 9);
        require(cloudComputeBoard(&plane, &normals, 0.3, board.data(), static_cast<int>(plane.size())) == 0,
            "BOARD reference frame estimation failed");
        int finiteBoard = 0;
        for (std::size_t i = 0; i < plane.size(); ++i)
        {
            if (std::isfinite(board[i * 9]) && std::isfinite(board[i * 9 + 1]) &&
                std::isfinite(board[i * 9 + 2]))
                ++finiteBoard;
        }
        require(finiteBoard > 0, "BOARD produced no finite reference frames");

        std::vector<float> shot(plane.size() * 352);
        require(cloudComputeShot352(&plane, &normals, 0.3, shot.data(), static_cast<int>(plane.size())) == 0,
            "SHOT352 computation failed");
        int finiteShot = 0;
        for (std::size_t i = 0; i < plane.size(); ++i)
        {
            if (std::isfinite(shot[i * 352]))
                ++finiteShot;
        }
        require(finiteShot > 0, "SHOT352 produced no finite descriptors");

        std::vector<float> pfh(plane.size() * 125);
        require(cloudComputePfh(&plane, &normals, 0.5, pfh.data(), static_cast<int>(plane.size())) == 0,
            "PFH computation failed");
        require(std::all_of(pfh.begin(), pfh.end(), [](float value) { return std::isfinite(value); }),
            "PFH produced non-finite values");

        const int subset[3] = {0, 10, 20};
        std::vector<float> subsetNormals(12);
        require(cloudEstimateNormalsIndices(&plane, 0.3, subset, 3, subsetNormals.data(), 12) == 0,
            "Indexed normal estimation failed");
        require(std::all_of(subsetNormals.begin(), subsetNormals.end(),
            [](float value) { return std::isfinite(value); }), "Indexed normals are not finite");

        Cloud organized;
        char samplePath[] = "../samples/data/pcd/milk_cartoon_all_small_clorox.pcd";
        require(loadPcdFile(samplePath, &organized) == 1, "Failed to load the organized sample cloud");
        require(organized.height > 1, "The sample cloud is not organized");

        const int organizedCount = static_cast<int>(organized.size());
        std::vector<float> integralNormals(static_cast<std::size_t>(organizedCount) * 4);
        const int integralStatus = cloudEstimateNormalsIntegral(
            &organized, 0.02, 10.0, 1, integralNormals.data(), organizedCount);
        require(integralStatus == 0,
            ("Integral image normal estimation failed with status " + std::to_string(integralStatus)).c_str());
        int finiteIntegralNormals = 0;
        for (int i = 0; i < organizedCount; ++i)
        {
            if (std::isfinite(integralNormals[i * 4]) &&
                std::isfinite(integralNormals[i * 4 + 1]) &&
                std::isfinite(integralNormals[i * 4 + 2]))
                ++finiteIntegralNormals;
        }
        require(finiteIntegralNormals > 0,
            ("Integral normals are all invalid (" + std::to_string(finiteIntegralNormals) + ")").c_str());
    }


    void uniformSampling()
    {
        Cloud cloud;
        for (int i = 0; i < 10; ++i)
            cloud.emplace_back(i * 0.1f, 0.0f, 0.0f);

        Cloud sampled;
        require(cloudUniformSampling(&cloud, 0.25, &sampled) == 0, "Uniform sampling failed");
        require(!sampled.empty() && sampled.size() < cloud.size(), "Uniform sampling returned an unexpected size");

        int indices[10] = {};
        const int count = cloudUniformSamplingIndices(&cloud, 0.25, indices, 10);
        require(count > 0 && count <= 10, "Uniform sampling indices failed");
        for (int i = 0; i < count; ++i)
            require(indices[i] >= 0 && static_cast<std::size_t>(indices[i]) < cloud.size(),
                "Uniform sampling index is out of range");
    }

    void grouping()
    {
        Cloud model;
        model.emplace_back(0.0f, 0.0f, 0.0f);
        model.emplace_back(1.0f, 0.0f, 0.0f);
        model.emplace_back(1.0f, 1.0f, 0.0f);
        model.emplace_back(0.0f, 1.0f, 0.0f);
        Cloud scene = model;

        const int query[4] = {0, 1, 2, 3};
        const int match[4] = {0, 1, 2, 3};
        const float distances[4] = {0.0f, 0.0f, 0.0f, 0.0f};

        int offsets[5] = {};
        int clusterQuery[4] = {};
        int clusterMatch[4] = {};
        float clusterDistances[4] = {};
        float transforms[64] = {};

        const int gcClusters = geometricConsistencyGrouping(
            &model, &scene, query, match, distances, 4, 0.01, 3,
            offsets, 5, clusterQuery, clusterMatch, clusterDistances, 4, transforms, 64);
        require(gcClusters >= 0, "Geometric consistency grouping failed");
        if (gcClusters > 0)
        {
            require(offsets[0] == 0 && offsets[gcClusters] > 0 && offsets[gcClusters] <= 4,
                "Geometric consistency grouping produced invalid offsets");
        }

        Cloud houghModel;
        for (int x = 0; x < 5; ++x)
            for (int y = 0; y < 5; ++y)
                houghModel.emplace_back(x * 0.2f, y * 0.2f, 0.0f);
        Cloud houghScene = houghModel;

        const int houghCount = static_cast<int>(houghModel.size());
        std::vector<int> houghQuery(houghCount);
        std::vector<int> houghMatch(houghCount);
        std::vector<float> houghDistances(houghCount, 0.0f);
        for (int i = 0; i < houghCount; ++i)
        {
            houghQuery[i] = i;
            houghMatch[i] = i;
        }

        pcl::PointCloud<pcl::Normal> modelNormals;
        pcl::PointCloud<pcl::Normal> sceneNormals;
        for (int i = 0; i < houghCount; ++i)
        {
            pcl::Normal normal;
            normal.normal_x = 0.0f;
            normal.normal_y = 0.0f;
            normal.normal_z = 1.0f;
            normal.curvature = 0.0f;
            modelNormals.push_back(normal);
            sceneNormals.push_back(normal);
        }

        std::vector<int> houghOffsets(houghCount + 1);
        std::vector<int> houghClusterQuery(houghCount);
        std::vector<int> houghClusterMatch(houghCount);
        std::vector<float> houghClusterDistances(houghCount);
        std::vector<float> houghTransforms(houghCount * 16);
        const int houghClusters = hough3DGrouping(
            &houghModel, &modelNormals, &houghScene, &sceneNormals,
            houghQuery.data(), houghMatch.data(), houghDistances.data(), houghCount, 0.5, 1.0,
            houghOffsets.data(), houghCount + 1,
            houghClusterQuery.data(), houghClusterMatch.data(), houghClusterDistances.data(), houghCount,
            houghTransforms.data(), houghCount * 16);
        require(houghClusters >= 0,
            ("Hough3D grouping failed with status " + std::to_string(houghClusters)).c_str());
        if (houghClusters > 0)
        {
            require(houghOffsets[0] == 0 && houghOffsets[houghClusters] > 0 &&
                houghOffsets[houghClusters] <= houghCount,
                "Hough3D grouping produced invalid offsets");
        }
    }


    void rangeImage()
    {
        Cloud cloud;
        for (int x = -5; x <= 5; ++x)
            for (int y = -5; y <= 5; ++y)
                cloud.emplace_back(x * 0.1f, y * 0.1f, 2.0f);

        void* image = rangeImageCreate(&cloud, 0.5 * 3.14159265358979323846 / 180.0,
            3.14159265358979323846 / 3.0, 3.14159265358979323846 / 6.0);
        require(image != nullptr, "Range image creation failed");

        const int width = rangeImageWidth(image);
        const int height = rangeImageHeight(image);
        require(width > 0 && height > 0, "Range image has an invalid size");

        std::vector<float> ranges(static_cast<std::size_t>(width) * height);
        const int count = rangeImageCopyRanges(image, ranges.data(), static_cast<int>(ranges.size()));
        require(count == width * height, "Range image range buffer has the wrong size");

        int finiteRanges = 0;
        for (float range : ranges)
        {
            if (std::isfinite(range) && range > 0.0f)
                ++finiteRanges;
        }
        require(finiteRanges > 0, "Range image contains no finite ranges");

        double point[4] = {};
        require(rangeImageGetPoint(image, width / 2, height / 2, point) == 0, "Range image center lookup failed");
        require(near(point[3], 2.0, 0.2), "Range image center range is wrong");
        rangeImageDestroy(image);
    }

    void rangeImagePose()
    {
        Cloud local;
        Cloud world;
        for (int x = -5; x <= 5; ++x)
            for (int y = -5; y <= 5; ++y)
            {
                local.emplace_back(x * .125f, y * .125f, 2);
                world.emplace_back(6, -1 + y * .125f, 2 - x * .125f);
            }

        const std::array<float, 16> pose{0, 0, 1, 4, 0, 1, 0, -1, -1, 0, 0, 2, 0, 0, 0, 1};
        using Image = std::unique_ptr<void, decltype(&rangeImageDestroy)>;
        Image reference(rangeImageCreate(&local, .02, 1.2, 1.2), rangeImageDestroy);
        Image posed(rangeImageCreateFromPose(&world, pose.data(), .02, 1.2, 1.2), rangeImageDestroy);
        require(reference && posed, "Range image creation with a rigid sensor pose failed");
        const int width = rangeImageWidth(reference.get());
        const int height = rangeImageHeight(reference.get());
        require(width > 0 && height > 0 && rangeImageWidth(posed.get()) == width && rangeImageHeight(posed.get()) == height,
            "Equivalent point geometry should occupy the same image grid");

        int finite = 0;
        for (int y = 0; y < height; ++y)
            for (int x = 0; x < width; ++x)
            {
                double camera_point[4], world_point[4];
                require(rangeImageGetPoint(reference.get(), x, y, camera_point) == 0 &&
                    rangeImageGetPoint(posed.get(), x, y, world_point) == 0, "Range image pixel lookup failed");
                if (!std::isfinite(camera_point[3]))
                {
                    require(!std::isfinite(world_point[3]), "Unexpected observed pixel in the posed image");
                    continue;
                }
                ++finite;
                require(near(world_point[3], camera_point[3]) && near(world_point[0], 4 + camera_point[2]) &&
                    near(world_point[1], -1 + camera_point[1]) && near(world_point[2], 2 - camera_point[0]),
                    "Range must be sensor-relative while XYZ remains in world coordinates");
            }
        require(finite > 20, "The posed range image has too few observed pixels");

        double center[4];
        require(rangeImageGetPoint(posed.get(), width / 2, height / 2, center) == 0 &&
            near(center[0], 6, .08) && near(center[1], -1, .08) && near(center[2], 2, .08) && near(center[3], 2, .02),
            "The sensor looks toward the middle of the world-space plane at range 2");

        auto scaled_pose = pose;
        scaled_pose[2] = 2;
        Image invalid(rangeImageCreateFromPose(&world, scaled_pose.data(), .02, 1.2, 1.2), rangeImageDestroy);
        require(!invalid, "A scaled sensor pose should be rejected");
    }


    void pointWithRange()
    {
        namespace fs = std::filesystem;
        const fs::path pcd = fs::temp_directory_path() / "pclcsharp_range.pcd";
        const fs::path ply = fs::temp_directory_path() / "pclcsharp_range.ply";

        void* cloud = createPointWithRange();
        require(cloud != nullptr, "Failed to create PointWithRange cloud");
        pushPointWithRange(cloud, 1.0, 2.0, 3.0, 4.5);
        pushPointWithRange(cloud, 5.0, 6.0, 7.0, 8.5);

        require(savePointWithRange(pcd.string().c_str(), cloud, 0) == 0, "Failed to save PointWithRange PCD");
        void* loaded = createPointWithRange();
        require(loadPointWithRange(pcd.string().c_str(), loaded) == 0, "Failed to load PointWithRange PCD");
        require(countPointWithRange(loaded) == 2, "PointWithRange PCD lost points");
        double values[4] = {};
        getPointWithRange(loaded, 1, values);
        require(near(values[0], 5.0) && near(values[3], 8.5), "PointWithRange PCD lost fields");

        require(savePointWithRange(ply.string().c_str(), cloud, 1) == 0, "Failed to save PointWithRange PLY");
        require(loadPointWithRange(ply.string().c_str(), loaded) == 0, "Failed to load PointWithRange PLY");
        getPointWithRange(loaded, 0, values);
        require(near(values[0], 1.0) && near(values[3], 4.5), "PointWithRange PLY lost fields");

        deletePointWithRange(loaded);
        deletePointWithRange(cloud);
        std::error_code error;
        fs::remove(pcd, error);
        fs::remove(ply, error);
    }


    void narf()
    {
        Cloud cloud;
        for (int x = -5; x <= 5; ++x)
            for (int y = -5; y <= 5; ++y)
                cloud.emplace_back(x * 0.1f, y * 0.1f, 2.0f);

        void* image = rangeImageCreate(&cloud, 0.5 * 3.14159265358979323846 / 180.0,
            3.14159265358979323846 / 3.0, 3.14159265358979323846 / 6.0);
        require(image != nullptr, "Range image creation failed");

        const int width = rangeImageWidth(image);
        const int height = rangeImageHeight(image);
        std::vector<int> borders(static_cast<std::size_t>(width) * height * 3);
        const int borderCount = rangeImageBorderDescriptionsEx(
            image, borders.data(), static_cast<int>(borders.size()));
        require(borderCount >= 0, "NARF border extraction failed");
        if (borderCount > 0)
            require(borders[2] >= 0, "NARF border traits are missing");

        std::vector<int> keypoints(static_cast<std::size_t>(width) * height);
        const int keypointCount = narfKeypointIndices(
            image, 0.5, 0.1, 0, keypoints.data(), static_cast<int>(keypoints.size()));
        require(keypointCount >= 0, "NARF keypoint extraction failed");

        if (keypointCount > 0)
        {
            const int capacity = -narfDescriptors(image, keypoints.data(), keypointCount, 0.5, 1, nullptr, 0);
            require(capacity >= 0 && capacity % 42 == 0, "Invalid NARF descriptor buffer size");
            std::vector<float> descriptors(capacity);
            const int descriptorCount = narfDescriptors(
                image, keypoints.data(), keypointCount, 0.5, 1,
                descriptors.data(), static_cast<int>(descriptors.size()));
            require(descriptorCount == capacity / 42, "NARF descriptor count does not match buffer size");
        }

        rangeImageDestroy(image);
    }


    void ism()
    {
        Cloud training;
        Cloud testing;
        char trainingPath[] = "../samples/data/pcd/ism_train_cat.pcd";
        char testingPath[] = "../samples/data/pcd/ism_test_cat.pcd";
        require(loadPcdFile(trainingPath, &training) == 1, "Failed to load ISM training data");
        require(loadPcdFile(testingPath, &testing) == 1, "Failed to load ISM test data");

        std::vector<float> trainingNormalValues(training.size() * 4);
        std::vector<float> testingNormalValues(testing.size() * 4);
        require(cloudEstimateNormals(
            &training, 25.0, trainingNormalValues.data(), static_cast<int>(training.size())) == 0,
            "Failed to estimate ISM training normals");
        require(cloudEstimateNormals(
            &testing, 25.0, testingNormalValues.data(), static_cast<int>(testing.size())) == 0,
            "Failed to estimate ISM test normals");

        pcl::PointCloud<pcl::Normal> trainingNormals;
        pcl::PointCloud<pcl::Normal> testingNormals;
        for (std::size_t i = 0; i < training.size(); ++i)
        {
            pcl::Normal normal;
            normal.normal_x = trainingNormalValues[i * 4];
            normal.normal_y = trainingNormalValues[i * 4 + 1];
            normal.normal_z = trainingNormalValues[i * 4 + 2];
            normal.curvature = trainingNormalValues[i * 4 + 3];
            trainingNormals.push_back(normal);
        }
        for (std::size_t i = 0; i < testing.size(); ++i)
        {
            pcl::Normal normal;
            normal.normal_x = testingNormalValues[i * 4];
            normal.normal_y = testingNormalValues[i * 4 + 1];
            normal.normal_z = testingNormalValues[i * 4 + 2];
            normal.curvature = testingNormalValues[i * 4 + 3];
            testingNormals.push_back(normal);
        }

        void* trainer = ismTrainerCreate();
        require(trainer != nullptr, "Failed to create ISM trainer");
        require(ismTrainerAdd(trainer, &training, &trainingNormals, 0) == 0, "Failed to add ISM training data");
        require(ismTrainerSetParameters(trainer, 2.0, 30.0, 0) == 0, "Failed to set ISM parameters");
        void* model = ismTrainerTrain(trainer);
        ismTrainerDestroy(trainer);
        require(model != nullptr, "ISM training failed");

        void* votes = ismClassify(model, &testing, &testingNormals, 0, 30.0);
        require(votes != nullptr, "ISM classification failed");
        const int voteCount = ismVoteCount(votes);
        require(voteCount > 0, "ISM produced no votes");

        std::vector<float> peaks(static_cast<std::size_t>(voteCount) * 5);
        const int peakCount = ismVoteFindPeaks(votes, 0, 300.0, 50.0, peaks.data(), static_cast<int>(peaks.size()));
        require(peakCount > 0, "ISM produced no peaks");

        ismVoteDestroy(votes);
        ismModelDestroy(model);
    }


    void version()
    {
        char buffer[64] = {};
        require(cloudPclVersion(buffer, sizeof(buffer)) == 0, "Failed to read the PCL version");
        const std::string version(buffer);
        require(!version.empty(), "PCL version is empty");
        require(version.find('.') != std::string::npos, "PCL version has no dots");
        require(cloudPclVersionMajor() >= 1, "PCL major version is invalid");
        require(cloudPclVersionMinor() >= 0, "PCL minor version is invalid");
        require(cloudPclVersionRevision() >= 0, "PCL revision version is invalid");
        require(cloudPclVersionNumber() > 0, "PCL numeric version is invalid");
    }


    void meshReconstruction()
    {
        Cloud cloud;
        for (int x = 0; x < 21; ++x)
            for (int y = 0; y < 21; ++y)
                cloud.emplace_back(x * 0.05f, y * 0.05f, 0.0f);

        std::vector<float> normalValues(cloud.size() * 4);
        require(cloudEstimateNormals(&cloud, 0.2, normalValues.data(), static_cast<int>(cloud.size())) == 0,
            "Failed to estimate mesh normals");

        pcl::PointCloud<pcl::Normal> normals;
        for (std::size_t i = 0; i < cloud.size(); ++i)
        {
            pcl::Normal normal;
            normal.normal_x = normalValues[i * 4];
            normal.normal_y = normalValues[i * 4 + 1];
            normal.normal_z = normalValues[i * 4 + 2];
            normal.curvature = normalValues[i * 4 + 3];
            normals.push_back(normal);
        }

        void* mesh = meshGreedyProjection(
            &cloud, &normals, 0.2, 2.5, 100,
            3.14159265358979323846 / 4.0,
            3.14159265358979323846 / 18.0,
            2.0 * 3.14159265358979323846 / 3.0, 1);
        require(mesh != nullptr, "Greedy projection triangulation failed");
        require(meshVertexCount(mesh) > 0, "Greedy projection produced no vertices");
        require(meshPolygonCount(mesh) > 0, "Greedy projection produced no polygons");
        meshDestroy(mesh);
    }


    void bspline()
    {
        Cloud surface;
        for (int x = -12; x <= 12; ++x)
            for (int y = -12; y <= 12; ++y)
            {
                const float px = x * 0.1f;
                const float py = y * 0.1f;
                surface.emplace_back(px, py, 0.2f * (px * px + py * py));
            }

        void* mesh = meshFitBSplineSurface(&surface, 3, 2, 3, 64, 0.2, 1.0, 0.2, 0.0);
        require(mesh != nullptr, "B-spline surface fitting failed");
        require(meshPolygonCount(mesh) > 0, "B-spline surface has no polygons");
        meshDestroy(mesh);

        void* trimmed = meshFitTrimmedBSplineSurface(&surface, 3, 2, 3, 64, 0.2, 1.0, 0.2, 0.0);
        require(trimmed != nullptr, "Trimmed B-spline surface fitting failed");
        require(meshPolygonCount(trimmed) > 0, "Trimmed B-spline surface has no polygons");
        meshDestroy(trimmed);

        Cloud circle;
        for (int i = 0; i < 64; ++i)
        {
            const float angle = static_cast<float>(i) * 2.0f * 3.14159265358979323846f / 64.0f;
            circle.emplace_back(std::cos(angle), std::sin(angle), 0.0f);
        }

        const int required = surfaceFitBSplineCurve2D(
            &circle, 3, 10, 2, 0.000001, 1.0, 8, nullptr, 0);
        require(required < 0, "B-spline curve probe did not report the required size");
        std::vector<float> sampled(static_cast<std::size_t>(-required));
        const int count = surfaceFitBSplineCurve2D(
            &circle, 3, 10, 2, 0.000001, 1.0, 8, sampled.data(),
            static_cast<int>(sampled.size()));
        require(count > 0, "B-spline curve fitting produced no samples");
        require(count * 3 == -required, "B-spline curve sample count is inconsistent");
    }

    struct TestCase
    {
        std::string_view name;
        void (*run)();
    };

    constexpr TestCase cases[] = {
        { "filters", filters },
        { "extract_indices", extractIndices },
        { "plane_projection", planeProjection },
        { "features", features },
        { "parallel_features", parallelFeatures },
        { "iss", iss },
        { "consensus", consensus },
        { "normal_consensus", normalConsensus },
        { "ground", ground },
        { "smoothing", smoothing },
        { "smoothing_normals", smoothingNormals },
        { "hulls", hulls },
        { "icp", icp },
        { "icp_single_iteration", icpSingleIteration },
        { "icp_non_linear", icpNonLinear },
        { "incremental_registration", incrementalRegistration },
        { "prerejective_registration", prerejectiveRegistration },
        { "gicp", gicp },
        { "ndt", ndt },
        { "transform", transform },
        { "concatenate", concatenate },
        { "search_index", searchIndex },
        { "round_models", roundModels },
        { "subset_search", subsetSearch },
        { "octree_compression", octreeCompression },
        { "octree_change", octreeChange },
        { "pcd_fields_filters", pcdFieldsFilters },
        { "pcd_fields_write", pcdFieldsWrite },
        { "conditional_removal", conditionalFiltering },
        { "feature_variants", featureVariants },
        { "uniform_sampling", uniformSampling },
        { "grouping", grouping },
        { "shot_matching", shotMatching },
        { "hypotheses", hypotheses },
        { "range_image", rangeImage },
        { "range_image_pose", rangeImagePose },
        { "point_with_range", pointWithRange },
        { "narf", narf },
        { "ism", ism },
        { "version", version },
        { "mesh_reconstruction", meshReconstruction },
        { "bspline", bspline },
        { "typed_filters", typedFilters },
        { "typed_point_clouds", typedPointClouds },
        { "invalid_input", invalidInput },
    };
}

int main(int argc, char* argv[])
{
    if (argc != 2)
    {
        std::cerr << "Usage: pcl_native_tests <test-case>\n";
        return 2;
    }

    for (const auto& test : cases)
    {
        if (test.name != argv[1])
            continue;
        try
        {
            test.run();
            return 0;
        }
        catch (const std::exception& error)
        {
            std::cerr << test.name << ": " << error.what() << '\n';
            return 1;
        }
    }

    std::cerr << "Unknown test case: " << argv[1] << '\n';
    return 2;
}
