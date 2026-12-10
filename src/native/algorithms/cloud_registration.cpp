#include "cloud_algorithms.h"

#include <memory>
#include <pcl/registration/gicp.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>

using namespace pcl_csharp;

namespace
{
    template <typename MakeRegistration>
    int alignClouds(const Cloud* source, const Cloud* target, Cloud* output, int min_points,
        int iterations, double transformation_epsilon, const float* initial_transform,
        float* transform, double* fitness, MakeRegistration make_registration)
    {
        if (!source || !target || !output || !transform || !fitness ||
            source->size() < static_cast<std::size_t>(min_points) ||
            target->size() < static_cast<std::size_t>(min_points) ||
            !hasFinitePoints(*source) || !hasFinitePoints(*target))
            return invalid_argument;

        try
        {
            auto registration = make_registration();
            registration->setInputSource(view(source));
            registration->setInputTarget(view(target));
            registration->setMaximumIterations(iterations);
            registration->setTransformationEpsilon(transformation_epsilon);

            using RowMajorMatrix = Eigen::Matrix<float, 4, 4, Eigen::RowMajor>;
            Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();
            if (initial_transform)
                guess = Eigen::Map<const RowMajorMatrix>(initial_transform);

            Cloud aligned;
            registration->align(aligned, guess);
            const auto final_transform = registration->getFinalTransformation();
            if (!final_transform.allFinite() || aligned.size() != source->size())
                return algorithm_failed;

            const double score = registration->getFitnessScore();
            Eigen::Map<RowMajorMatrix> output_transform(transform);
            output_transform = final_transform;
            *fitness = score;
            *output = std::move(aligned);
            return registration->hasConverged() ? 1 : 0;
        }
        catch (...)
        {
            return algorithm_failed;
        }
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudAlignIcp(
    const Cloud* source, const Cloud* target, Cloud* output, int iterations,
    double max_distance, double transformation_epsilon, const float* initial_transform,
    float* transform, double* fitness)
{
    return alignClouds(source, target, output, 3, iterations, transformation_epsilon,
        initial_transform, transform, fitness, [&]
    {
        auto registration = std::make_unique<pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ>>();
        registration->setMaxCorrespondenceDistance(max_distance);
        return registration;
    });
}

PCL_CSHARP_EXPORT int __stdcall cloudAlignGicp(
    const Cloud* source, const Cloud* target, Cloud* output, int iterations,
    double max_distance, double transformation_epsilon, int correspondence_neighbors,
    const float* initial_transform, float* transform, double* fitness)
{
    return alignClouds(source, target, output, (std::max)(4, correspondence_neighbors), iterations, transformation_epsilon,
        initial_transform, transform, fitness, [&]
    {
        auto registration = std::make_unique<pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ>>();
        registration->setMaxCorrespondenceDistance(max_distance);
        registration->setCorrespondenceRandomness(correspondence_neighbors);
        return registration;
    });
}

PCL_CSHARP_EXPORT int __stdcall cloudAlignNdt(
    const Cloud* source, const Cloud* target, Cloud* output, int iterations,
    float resolution, double step_size, double transformation_epsilon,
    const float* initial_transform, float* transform, double* fitness)
{
    return alignClouds(source, target, output, 3, iterations, transformation_epsilon,
        initial_transform, transform, fitness, [&]
    {
        auto registration = std::make_unique<pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ>>();
        registration->setResolution(resolution);
        registration->setStepSize(step_size);
        return registration;
    });
}
