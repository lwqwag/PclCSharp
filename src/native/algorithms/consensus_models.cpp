#include "cloud_algorithms.h"

#include <cmath>
#include <limits>
#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>

using namespace pcl_csharp;

PCL_CSHARP_EXPORT int __stdcall cloudFitModelFromNormals(
    const Cloud* input, const pcl::PointCloud<pcl::Normal>* normals, int model,
    double distance_threshold, int max_iterations, double normal_weight,
    double lower_limit, double upper_limit, int optimize,
    float* coefficients, int coefficient_count, int* output_indices, int index_capacity)
{
    const bool cylinder = model == 4;
    const bool cone = model == 7;
    if ((model != 3 && !cylinder && !cone) || (cone && upper_limit > std::acos(0.0)) || !input || !normals || normals->size() != input->size() ||
        index_capacity < 0 || input->size() != static_cast<std::size_t>(index_capacity) ||
        !coefficients || coefficient_count != (model == 3 ? 4 : 7) || (index_capacity && !output_indices) ||
        !std::isfinite(distance_threshold) || distance_threshold <= 0 || max_iterations <= 0 ||
        !(normal_weight >= 0 && normal_weight <= 1) ||
        !(lower_limit >= 0 && lower_limit < upper_limit) || !std::isfinite(upper_limit) || !hasFinitePoints(*input))
        return invalid_argument;
    if (index_capacity < (cylinder ? 2 : 3)) return 0;
    for (const auto& n : *normals)
    {
        const float length2 = n.getNormalVector3fMap().squaredNorm();
        if (!std::isfinite(length2) || length2 == 0 || !std::isfinite(n.curvature))
            return invalid_argument;
    }
    try
    {
        using Normals = pcl::PointCloud<pcl::Normal>;
        pcl::SACSegmentationFromNormals<pcl::PointXYZ, pcl::Normal> segmentation;
        segmentation.setInputCloud(view(input));
        segmentation.setInputNormals(Normals::ConstPtr(normals, [](const Normals*) {}));
        segmentation.setModelType(cone ? pcl::SACMODEL_CONE :
            cylinder ? pcl::SACMODEL_CYLINDER : pcl::SACMODEL_NORMAL_PLANE);
        segmentation.setMethodType(pcl::SAC_RANSAC);
        segmentation.setNormalDistanceWeight(normal_weight);
        if (cone) segmentation.setMinMaxOpeningAngle(lower_limit, upper_limit);
        if (cylinder) segmentation.setRadiusLimits(lower_limit, std::min(upper_limit, double(std::numeric_limits<float>::max())));
        segmentation.setOptimizeCoefficients(optimize != 0);
        segmentation.setDistanceThreshold(distance_threshold);
        segmentation.setMaxIterations(max_iterations);

        pcl::PointIndices inliers;
        pcl::ModelCoefficients result;
        segmentation.segment(inliers, result);
        if (inliers.indices.empty()) return 0;
        if (result.values.size() != static_cast<std::size_t>(coefficient_count) ||
            inliers.indices.size() > input->size()) return algorithm_failed;
        if (!std::all_of(result.values.begin(), result.values.end(), [](float f) { return std::isfinite(f); }) ||
            ((cylinder || cone) && (result.values[6] <= 0 || result.values[6] < lower_limit || result.values[6] > upper_limit)))
            return 0;
        std::copy(result.values.begin(), result.values.end(), coefficients);
        std::copy(inliers.indices.begin(), inliers.indices.end(), output_indices);
        return static_cast<int>(inliers.indices.size());
    }
    catch (...) { return algorithm_failed; }
}

PCL_CSHARP_EXPORT int __stdcall cloudFitConsensusModel(
    const Cloud* input, int model, double distance_threshold, int max_iterations,
    float* coefficients, int coefficient_count, int* output_indices, int index_capacity)
{
    return cloudFitConsensusModelWithLimits(input, model, distance_threshold, max_iterations, 0,
        std::numeric_limits<double>::max(), 1, coefficients, coefficient_count, output_indices, index_capacity);
}

PCL_CSHARP_EXPORT int __stdcall cloudFitConsensusModelWithLimits(
    const Cloud* input, int model, double distance_threshold, int max_iterations,
    double min_radius, double max_radius, int optimize,
    float* coefficients, int coefficient_count, int* output_indices, int index_capacity)
{
    int model_type;
    int sample_size;
    int required_coefficients;
    switch (model)
    {
        case 0: model_type = pcl::SACMODEL_PLANE; sample_size = 3; required_coefficients = 4; break;
        case 1: model_type = pcl::SACMODEL_LINE; sample_size = 2; required_coefficients = 6; break;
        case 2: model_type = pcl::SACMODEL_SPHERE; sample_size = 4; required_coefficients = 4; break;
        case 5: model_type = pcl::SACMODEL_CIRCLE2D; sample_size = 3; required_coefficients = 3; break;
        case 6: model_type = pcl::SACMODEL_CIRCLE3D; sample_size = 3; required_coefficients = 7; break;
        default: return invalid_argument;
    }

    if (!std::isfinite(distance_threshold) || distance_threshold <= 0 || max_iterations <= 0 ||
        !(min_radius >= 0 && min_radius < max_radius) || !std::isfinite(max_radius) ||
        !input || !coefficients || coefficient_count != required_coefficients || index_capacity < 0 ||
        input->size() != static_cast<std::size_t>(index_capacity) ||
        (index_capacity != 0 && !output_indices) || !hasFinitePoints(*input))
        return invalid_argument;
    if (index_capacity < sample_size)
        return 0;

    try
    {
        pcl::SACSegmentation<pcl::PointXYZ> segmentation;
        segmentation.setInputCloud(view(input));
        segmentation.setModelType(model_type);
        segmentation.setMethodType(pcl::SAC_RANSAC);
        // PCL only applies radius limits if both differ from the model defaults.
        if (model == 5 || model == 6)
            segmentation.setRadiusLimits(min_radius, std::min(max_radius, double(std::numeric_limits<float>::max())));
        segmentation.setOptimizeCoefficients(optimize != 0);
        segmentation.setDistanceThreshold(distance_threshold);
        segmentation.setMaxIterations(max_iterations);

        pcl::PointIndices inliers;
        pcl::ModelCoefficients model_coefficients;
        segmentation.segment(inliers, model_coefficients);
        if (inliers.indices.empty())
            return 0;
        if (model_coefficients.values.size() != static_cast<std::size_t>(coefficient_count) ||
            inliers.indices.size() > static_cast<std::size_t>(index_capacity))
            return algorithm_failed;

        if (model == 5 || model == 6)
        {
            const auto& values = model_coefficients.values;
            const float radius = values[model == 5 ? 2 : 3];
            if (!std::all_of(values.begin(), values.end(), [](float f) { return std::isfinite(f); }) ||
                radius <= 0 || radius < min_radius || radius > max_radius) return 0;
        }
        std::copy(model_coefficients.values.begin(), model_coefficients.values.end(), coefficients);
        std::copy(inliers.indices.begin(), inliers.indices.end(), output_indices);
        return static_cast<int>(inliers.indices.size());
    }
    catch (...)
    {
        return algorithm_failed;
    }
}
