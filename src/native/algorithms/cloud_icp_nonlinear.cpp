#include "cloud_algorithms.h"

#include <cmath>
#include <limits>
#include <mutex>
#include <pcl/common/transforms.h>
#include <pcl/point_representation.h>
#include <pcl/registration/icp_nl.h>
#include <pcl/search/kdtree.h>

namespace pcl_csharp
{
    struct IncrementalRegistrationState
    {
        pcl::PointCloud<pcl::PointNormal>::ConstPtr previous_frame;
        Eigen::Matrix4f previous_to_first = Eigen::Matrix4f::Identity();
        std::mutex mutex;
    };
}

using namespace pcl_csharp;

namespace
{
    using NormalCloud = pcl::PointCloud<pcl::PointNormal>;
    using RowMajorMatrix = Eigen::Matrix<float, 4, 4, Eigen::RowMajor>;
    // PCL's rigid LM warp has six parameters and one residual per match.
    constexpr int min_correspondences = 6;

    struct IcpOptions
    {
        int iterations;
        double max_distance;
        double transformation_epsilon;
        float curvature_weight;

        bool valid() const
        {
            return iterations > 0 && max_distance > 0 && std::isfinite(max_distance) &&
                transformation_epsilon > 0 && std::isfinite(transformation_epsilon) &&
                curvature_weight >= 0 && std::isfinite(curvature_weight);
        }
    };

    class CurvatureRepresentation final : public pcl::PointRepresentation<pcl::PointNormal>
    {
    public:
        explicit CurvatureRepresentation(float weight)
        {
            nr_dimensions_ = 4;
            const float scales[] = { 1, 1, 1, weight };
            setRescaleValues(scales);
        }

        void copyToFloatArray(const pcl::PointNormal& point, float* values) const override
        {
            values[0] = point.x;
            values[1] = point.y;
            values[2] = point.z;
            values[3] = point.curvature;
        }
    };

    class RigidEstimation final
        : public pcl::registration::TransformationEstimationLM<pcl::PointNormal, pcl::PointNormal>
    {
    public:
        void estimateRigidTransformation(const NormalCloud& source, const NormalCloud& target,
            const pcl::Correspondences& correspondences, Eigen::Matrix4f& transform) const override
        {
            // With a uniform displacement, the scalar LM residuals have dependent gradients.
            // The mean displacement gives the exact translation for this case.
            Eigen::Vector3d sum = Eigen::Vector3d::Zero();
            const auto& first = correspondences.front();
            const Eigen::Vector3d first_from = source[first.index_query].getVector3fMap().cast<double>();
            const Eigen::Vector3d first_to = target[first.index_match].getVector3fMap().cast<double>();
            const Eigen::Vector3d first_delta = first_to - first_from;
            const double first_scale = (std::max)(first_from.cwiseAbs().maxCoeff(), first_to.cwiseAbs().maxCoeff());
            for (const auto& match : correspondences)
            {
                const Eigen::Vector3d from = source[match.index_query].getVector3fMap().cast<double>();
                const Eigen::Vector3d to = target[match.index_match].getVector3fMap().cast<double>();
                const Eigen::Vector3d delta = to - from;
                const double scale = (std::max)({first_scale, from.cwiseAbs().maxCoeff(), to.cwiseAbs().maxCoeff()});
                const double tolerance = 8 * std::numeric_limits<float>::epsilon() * scale;
                if ((delta - first_delta).cwiseAbs().maxCoeff() > tolerance)
                {
                    TransformationEstimationLM::estimateRigidTransformation(source, target, correspondences, transform);
                    return;
                }
                sum += delta;
            }
            transform.setIdentity();
            transform.topRightCorner<3, 1>() = (sum / static_cast<double>(correspondences.size())).cast<float>();
        }
    };

    class NonLinearIcp final : public pcl::IterativeClosestPointNonLinear<pcl::PointNormal, pcl::PointNormal>
    {
    public:
        NonLinearIcp()
        {
            pcl::Registration<pcl::PointNormal, pcl::PointNormal>::min_number_correspondences_ = min_correspondences;
            setTransformationEstimation(pcl::make_shared<RigidEstimation>());
        }
    };

    bool validFrame(const NormalCloud* cloud, float curvature_weight)
    {
        return cloud && cloud->size() >= min_correspondences &&
            std::all_of(cloud->begin(), cloud->end(), [curvature_weight](const pcl::PointNormal& point)
            {
                return pcl::isXYZFinite(point) && pcl::isNormalFinite(point) &&
                    (curvature_weight == 0 || std::isfinite(point.curvature * curvature_weight));
            });
    }

    bool readGuess(const float* initial_transform, Eigen::Matrix4f& guess)
    {
        guess.setIdentity();
        if (initial_transform)
            guess = Eigen::Map<const RowMajorMatrix>(initial_transform);
        return guess.allFinite() && guess.row(3) == Eigen::RowVector4f(0, 0, 0, 1);
    }

    int findTransform(const NormalCloud::ConstPtr& source, const NormalCloud::ConstPtr& target,
        const IcpOptions& options, const Eigen::Matrix4f& guess, Eigen::Matrix4f& transform, double& fitness)
    {
        NormalCloud::ConstPtr input = source;
        if (!guess.isIdentity(0))
        {
            // ICP's initial-guess path only transforms XYZ and normals into its temporary cloud.
            // Apply the guess here to retain the original curvature for correspondence search.
            NormalCloud::Ptr guessed(new NormalCloud);
            pcl::transformPointCloudWithNormals(*source, *guessed, guess);
            if (!validFrame(guessed.get(), options.curvature_weight))
                return invalid_argument;
            input = guessed;
        }

        NonLinearIcp registration;
        registration.setInputSource(input);
        registration.setInputTarget(target);
        registration.setMaximumIterations(options.iterations);
        registration.setMaxCorrespondenceDistance(options.max_distance);
        registration.setTransformationEpsilon(options.transformation_epsilon);
        registration.getConvergeCriteria()->setFailureAfterMaximumIterations(true);
        if (options.curvature_weight > 0)
        {
            // Use the same preconfigured search tree for ICP correspondences and for the fitness score.
            auto tree = pcl::make_shared<pcl::search::KdTree<pcl::PointNormal>>();
            tree->setPointRepresentation(pcl::make_shared<CurvatureRepresentation>(options.curvature_weight));
            tree->setInputCloud(target);
            registration.setSearchMethodTarget(tree, true);
        }

        NormalCloud aligned;
        registration.align(aligned);
        if (!registration.hasConverged())
            return 0;

        transform = registration.getFinalTransformation() * guess;
        if (!transform.allFinite() || aligned.size() != source->size() || !validFrame(&aligned, options.curvature_weight))
            return algorithm_failed;
        fitness = registration.getFitnessScore();
        return std::isfinite(fitness) ? 1 : algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudAlignIcpNonLinear(const NormalCloud* source, const NormalCloud* target,
    NormalCloud* output, int iterations, double max_distance, double transformation_epsilon,
    float curvature_weight, const float* initial_transform, float* transform, double* fitness)
{
    const IcpOptions options{iterations, max_distance, transformation_epsilon, curvature_weight};
    Eigen::Matrix4f guess;
    if (!output || !transform || !fitness || !options.valid() || !readGuess(initial_transform, guess) ||
        !validFrame(source, curvature_weight) || !validFrame(target, curvature_weight))
        return invalid_argument;

    Eigen::Map<RowMajorMatrix> result(transform);
    result.setIdentity();
    *fitness = std::numeric_limits<double>::infinity();
    try
    {
        Eigen::Matrix4f source_to_target;
        double score;
        const int status = findTransform(NormalCloud::ConstPtr(source, [](const NormalCloud*) {}),
            NormalCloud::ConstPtr(target, [](const NormalCloud*) {}), options, guess, source_to_target, score);
        if (status != 1)
            return status;

        NormalCloud aligned;
        pcl::transformPointCloudWithNormals(*source, aligned, source_to_target);
        if (!validFrame(&aligned, curvature_weight))
            return algorithm_failed;
        *output = std::move(aligned);
        result = source_to_target;
        *fitness = score;
        return 1;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT IncrementalRegistrationState* __stdcall cloudCreateIncrementalRegistration()
{
    try
    {
        return new IncrementalRegistrationState;
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void __stdcall cloudDeleteIncrementalRegistration(IncrementalRegistrationState* state)
{
    delete state;
}

PCL_CSHARP_EXPORT int __stdcall cloudRegisterIncrementalFrame(IncrementalRegistrationState* state,
    const NormalCloud* frame, NormalCloud* output, int iterations, double max_distance,
    double transformation_epsilon, float curvature_weight, const float* initial_transform,
    float* transform_to_first, double* fitness)
{
    const IcpOptions options{iterations, max_distance, transformation_epsilon, curvature_weight};
    Eigen::Matrix4f guess;
    if (!state || !output || !transform_to_first || !fitness || !options.valid() ||
        !readGuess(initial_transform, guess) || !validFrame(frame, curvature_weight))
        return invalid_argument;

    try
    {
        const std::lock_guard<std::mutex> lock(state->mutex);
        Eigen::Map<RowMajorMatrix> result(transform_to_first);
        result = state->previous_to_first;
        *fitness = std::numeric_limits<double>::infinity();

        Eigen::Matrix4f current_to_first = Eigen::Matrix4f::Identity();
        double score = 0;
        if (state->previous_frame)
        {
            if (!validFrame(state->previous_frame.get(), curvature_weight))
                return invalid_argument;
            Eigen::Matrix4f current_to_previous;
            const int status = findTransform(NormalCloud::ConstPtr(frame, [](const NormalCloud*) {}),
                state->previous_frame, options, guess, current_to_previous, score);
            if (status != 1)
                return status;
            current_to_first = state->previous_to_first * current_to_previous;
            if (!current_to_first.allFinite())
                return algorithm_failed;
        }

        // Keep the raw frame for the next pair, even when frame and output alias.
        NormalCloud::ConstPtr snapshot(new NormalCloud(*frame));
        NormalCloud aligned;
        pcl::transformPointCloudWithNormals(*snapshot, aligned, current_to_first);
        if (!validFrame(&aligned, curvature_weight))
            return algorithm_failed;
        *output = std::move(aligned);
        state->previous_frame = std::move(snapshot);
        state->previous_to_first = current_to_first;
        result = current_to_first;
        *fitness = score;
        return 1;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}
