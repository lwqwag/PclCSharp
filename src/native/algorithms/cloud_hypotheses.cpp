#include "cloud_algorithms.h"

// Load before hv_go.h, which transitively includes the depth buffer implementation.
#ifdef PCLCSHARP_FIX_OCCLUSION_REASONING
#include "occlusion_reasoning_corrected.hpp"
#endif
#include <pcl/recognition/hv/hv_go.h>
#ifdef PCLCSHARP_FIX_HV_GO
#include "hv_go_corrected.hpp"
#endif

#include <cmath>
#include <limits>
#include <vector>

using namespace pcl_csharp;

namespace
{
    class Verifier : public pcl::GlobalHypothesesVerification<pcl::PointXYZ, pcl::PointXYZ>
    {
        using Base = pcl::HypothesisVerification<pcl::PointXYZ, pcl::PointXYZ>;
    public:
        bool hasVisibleModel() const
        {
            return std::any_of(Base::visible_models_.begin(), Base::visible_models_.end(),
                [](const auto& model) { return !model->empty(); });
        }

        // GHV compacts away invalid scene normals but only rebuilds its
        // search tree when clutter detection is enabled.
        bool prepareScene(float radius, bool clutter)
        {
            if (Base::scene_cloud_downsampled_->size() < 3) return false;

            pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
            estimator.setInputCloud(Base::scene_cloud_downsampled_);
            estimator.setRadiusSearch(radius);
            pcl::PointCloud<pcl::Normal> normals;
            estimator.compute(normals);
            std::size_t valid = 0;
            for (const auto& n : normals)
                if (pcl::isNormalFinite(n)) ++valid;
            return valid >= 3 && (clutter || valid == normals.size());
        }
    };

    bool validCloud(const Cloud* cloud, float resolution, bool occlusion)
    {
        if (!cloud || cloud->size() < 3 || !hasFinitePoints(*cloud)) return false;
        bool projectable = false;
        for (const auto& p : *cloud)
        {
            if (p.getVector3fMap().cwiseAbs().maxCoeff() / resolution >= 1e9f) return false;
            if (!occlusion) continue;
            if (p.z <= 0 || !std::isfinite(p.x / p.z) || !std::isfinite(p.y / p.z)) return false;
            projectable |= p.x != 0 || p.y != 0;
        }
        return !occlusion || projectable;
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudVerifyHypotheses(
    const Cloud* scene, const Cloud* const* aligned, int count,
    float resolution, float inlier, float normal_radius, float occlusion_threshold, int occlusion,
    float regularizer, float clutter_radius, float clutter_regularizer, int detect_clutter,
    float occupancy_resolution, unsigned char* mask)
{
    for (float value : {resolution, inlier, normal_radius, occlusion_threshold, clutter_radius, occupancy_resolution})
        if (!(value > 0) || !std::isfinite(value)) return invalid_argument;
    if (!(regularizer >= 0) || !std::isfinite(regularizer) ||
        !(clutter_regularizer >= 0) || !std::isfinite(clutter_regularizer) ||
        count < 0 || (count && (!aligned || !mask)) || !validCloud(scene, resolution, occlusion != 0))
        return invalid_argument;
    if (!count) return 0;
    try
    {
        std::vector<Cloud::ConstPtr> models;
        Eigen::Vector3f low = Eigen::Vector3f::Constant(std::numeric_limits<float>::max());
        Eigen::Vector3f high = -low;
        for (int i = 0; i < count; ++i)
        {
            if (!validCloud(aligned[i], resolution, occlusion != 0)) return invalid_argument;
            models.push_back(view(aligned[i]));
            for (const auto& p : *models.back())
            {
                low = low.cwiseMin(p.getVector3fMap());
                high = high.cwiseMax(p.getVector3fMap());
            }
        }
        // PCL allocates a dense occupancy array with signed int dimensions.
        double cells = 1;
        for (int d = 0; d < 3; ++d)
            cells *= std::ceil((high[d] - low[d]) / occupancy_resolution) + 1.0;
        if (cells > std::numeric_limits<int>::max()) return invalid_argument;

        Verifier verifier;
        verifier.setResolution(resolution);
        verifier.setResolutionOccupancyGrid(occupancy_resolution);
        verifier.setInlierThreshold(inlier);
        verifier.setRadiusNormals(normal_radius);
        verifier.setOcclusionThreshold(occlusion_threshold);
        verifier.setRegularizer(regularizer);
        verifier.setRadiusClutter(clutter_radius);
        verifier.setClutterRegularizer(clutter_regularizer);
        verifier.setDetectClutter(detect_clutter != 0);
        auto target = std::make_shared<Cloud>(*view(scene));
        verifier.setSceneCloud(target);
        if (!verifier.prepareScene(normal_radius, detect_clutter != 0)) return invalid_argument;
        verifier.setOcclusionCloud(target);
        verifier.addModels(models, occlusion != 0);
        if (!occlusion) verifier.addCompleteModels(models);
        if (!verifier.hasVisibleModel())
        {
            std::fill_n(mask, count, 0);
            return 0;
        }
        verifier.verify();
        std::vector<bool> accepted;
        verifier.getMask(accepted);
        if (accepted.size() != models.size()) return algorithm_failed;
        std::copy(accepted.begin(), accepted.end(), mask);
        return 0;
    }
    catch (...) { return algorithm_failed; }
}
