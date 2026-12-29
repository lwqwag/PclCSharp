#include "cloud_algorithms.h"
#include "cloud_features.h"

#include <cmath>
#include <iterator>
#include <limits>
#include <pcl/common/centroid.h>
#include <pcl/registration/sample_consensus_prerejective.h>

using namespace pcl_csharp;

namespace
{
    int computeRegistrationFeatures(const Cloud::ConstPtr& cloud, double normal_radius, double feature_radius,
        FpfhCloud& descriptors)
    {
        // A viewpoint attached to the cloud keeps normal signs consistent under a rigid transform.
        Eigen::Vector4f centroid;
        pcl::compute3DCentroid(*cloud, centroid);
        const Eigen::Vector3f viewpoint = centroid.head<3>();
        if (!viewpoint.allFinite())
            return 0;

        const int status = computeFpfh(cloud, normal_radius, feature_radius, descriptors, &viewpoint);
        if (status == invalid_argument)
            return 0;
        if (status < 0)
            return status;

        return std::all_of(descriptors.begin(), descriptors.end(), [](const pcl::FPFHSignature33& descriptor)
        {
            return std::all_of(std::begin(descriptor.histogram), std::end(descriptor.histogram),
                [](float bin) { return std::isfinite(bin); });
        }) ? 1 : 0;
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudAlignPrerejective(const Cloud* source, const Cloud* target, Cloud* output,
    double normal_radius, double feature_radius, double max_distance, int iterations, int number_of_samples,
    int correspondence_randomness, float similarity_threshold, float inlier_fraction, float* transform,
    double* fitness)
{
    if (!source || !target || !output || !transform || !fitness ||
        !(normal_radius > 0.0 && feature_radius > normal_radius) || !std::isfinite(feature_radius) ||
        !(max_distance > 0.0) || !std::isfinite(max_distance) || iterations <= 0 || number_of_samples < 3 ||
        correspondence_randomness < 1 || !(similarity_threshold >= 0.0f && similarity_threshold < 1.0f) ||
        !(inlier_fraction > 0.0f && inlier_fraction <= 1.0f) ||
        source->size() < static_cast<std::size_t>(number_of_samples) ||
        target->size() < static_cast<std::size_t>((std::max)(number_of_samples, correspondence_randomness)) ||
        !hasFinitePoints(*source) || !hasFinitePoints(*target))
        return invalid_argument;

    using RowMajorMatrix = Eigen::Matrix<float, 4, 4, Eigen::RowMajor>;
    Eigen::Map<RowMajorMatrix> output_transform(transform);
    output_transform.setIdentity();
    *fitness = std::numeric_limits<double>::infinity();

    try
    {
        const auto from = view(source);
        const auto to = view(target);
        FpfhCloud::Ptr from_features(new FpfhCloud);
        FpfhCloud::Ptr to_features(new FpfhCloud);
        int status = computeRegistrationFeatures(from, normal_radius, feature_radius, *from_features);
        if (status != 1)
            return status;
        status = computeRegistrationFeatures(to, normal_radius, feature_radius, *to_features);
        if (status != 1)
            return status;

        pcl::SampleConsensusPrerejective<pcl::PointXYZ, pcl::PointXYZ, pcl::FPFHSignature33> registration;
        registration.setInputSource(from);
        registration.setInputTarget(to);
        registration.setSourceFeatures(from_features);
        registration.setTargetFeatures(to_features);
        registration.setMaximumIterations(iterations);
        registration.setNumberOfSamples(number_of_samples);
        registration.setCorrespondenceRandomness(correspondence_randomness);
        registration.setSimilarityThreshold(similarity_threshold);
        registration.setMaxCorrespondenceDistance(max_distance);
        registration.setInlierFraction(inlier_fraction);

        Cloud aligned;
        registration.align(aligned);
        if (!registration.hasConverged())
            return 0;

        const auto final_transform = registration.getFinalTransformation();
        const double score = registration.getFitnessScore();
        if (!final_transform.allFinite() || aligned.size() != from->size() || !hasFinitePoints(aligned) ||
            !std::isfinite(score))
            return algorithm_failed;

        *output = std::move(aligned);
        output_transform = final_transform;
        *fitness = score;
        return 1;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}
