#include "cloud_algorithms.h"

#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>

using namespace pcl_csharp;

PCL_CSHARP_EXPORT int __stdcall cloudFitConsensusModel(
    const Cloud* input, int model, double distance_threshold, int max_iterations,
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
        default: return invalid_argument;
    }

    if (!input || !coefficients || coefficient_count != required_coefficients || index_capacity < 0 ||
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
        segmentation.setOptimizeCoefficients(true);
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

        std::copy(model_coefficients.values.begin(), model_coefficients.values.end(), coefficients);
        std::copy(inliers.indices.begin(), inliers.indices.end(), output_indices);
        return static_cast<int>(inliers.indices.size());
    }
    catch (...)
    {
        return algorithm_failed;
    }
}
