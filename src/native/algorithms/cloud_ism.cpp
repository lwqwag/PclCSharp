#include "cloud_algorithms.h"

#include <pcl/features/fpfh.h>
#include <pcl/features/impl/fpfh.hpp>
#include <pcl/recognition/implicit_shape_model.h>

#include <vector>

using namespace pcl_csharp;

namespace
{
    using NormalCloud = pcl::PointCloud<pcl::Normal>;
    using IsmFeature = pcl::FPFHEstimation<pcl::PointXYZ, pcl::Normal, pcl::Histogram<153>>;

    struct IsmModelHandle
    {
        pcl::features::ISMModel::Ptr model;
    };

    struct IsmVoteHandle
    {
        pcl::features::ISMVoteList<pcl::PointXYZ>::Ptr votes;
    };

    struct IsmTrainerHandle
    {
        std::vector<Cloud::Ptr> clouds;
        std::vector<NormalCloud::Ptr> normals;
        std::vector<unsigned int> classes;
        double samplingSize = 0.03;
        double featureRadius = 0.05;
        int clusters = 0;
    };

    IsmFeature::Ptr makeFeatureEstimator(double radius)
    {
        IsmFeature::Ptr feature(new IsmFeature);
        feature->setRadiusSearch(static_cast<float>(radius));
        return feature;
    }
}

PCL_CSHARP_EXPORT void* __stdcall ismTrainerCreate()
{
    try
    {
        return new IsmTrainerHandle;
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void __stdcall ismTrainerDestroy(void* trainer)
{
    delete static_cast<IsmTrainerHandle*>(trainer);
}

PCL_CSHARP_EXPORT int __stdcall ismTrainerAdd(
    void* trainer, const Cloud* cloud, const void* normalsPointer, int classId)
{
    auto* handle = static_cast<IsmTrainerHandle*>(trainer);
    const auto* normals = static_cast<const NormalCloud*>(normalsPointer);
    if (!handle || !cloud || !normals || normals->size() != cloud->size() || classId < 0)
        return invalid_argument;

    try
    {
        handle->clouds.emplace_back(new Cloud(*cloud));
        handle->normals.emplace_back(new NormalCloud(*normals));
        handle->classes.push_back(static_cast<unsigned int>(classId));
        return 0;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall ismTrainerSetParameters(
    void* trainer, double samplingSize, double featureRadius, int numberOfClusters)
{
    auto* handle = static_cast<IsmTrainerHandle*>(trainer);
    if (!handle || !(samplingSize > 0.0) || !std::isfinite(samplingSize) ||
        !(featureRadius > 0.0) || !std::isfinite(featureRadius) || numberOfClusters < 0)
        return invalid_argument;

    handle->samplingSize = samplingSize;
    handle->featureRadius = featureRadius;
    handle->clusters = numberOfClusters;
    return 0;
}

PCL_CSHARP_EXPORT void* __stdcall ismTrainerTrain(void* trainer)
{
    auto* handle = static_cast<IsmTrainerHandle*>(trainer);
    if (!handle || handle->clouds.empty() || handle->clouds.size() != handle->normals.size())
        return nullptr;

    try
    {
        pcl::ism::ImplicitShapeModelEstimation<153, pcl::PointXYZ, pcl::Normal> estimator;
        estimator.setTrainingClouds(handle->clouds);
        estimator.setTrainingNormals(handle->normals);
        estimator.setTrainingClasses(handle->classes);
        estimator.setSamplingSize(static_cast<float>(handle->samplingSize));
        estimator.setFeatureEstimator(makeFeatureEstimator(handle->featureRadius));
        if (handle->clusters > 0)
            estimator.setNumberOfClusters(static_cast<unsigned int>(handle->clusters));

        pcl::features::ISMModel::Ptr model(new pcl::features::ISMModel);
        if (!estimator.trainISM(model))
            return nullptr;

        auto* result = new IsmModelHandle;
        result->model = model;
        return result;
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void __stdcall ismModelDestroy(void* model)
{
    delete static_cast<IsmModelHandle*>(model);
}

PCL_CSHARP_EXPORT void* __stdcall ismModelLoad(const char* path)
{
    if (!path)
        return nullptr;

    try
    {
        auto model = pcl::features::ISMModel::Ptr(new pcl::features::ISMModel);
        std::string file(path);
        if (!model->loadModelFromfile(file))
            return nullptr;
        auto* handle = new IsmModelHandle;
        handle->model = model;
        return handle;
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT int __stdcall ismModelSave(void* model, const char* path)
{
    auto* handle = static_cast<IsmModelHandle*>(model);
    if (!handle || !handle->model || !path)
        return invalid_argument;

    try
    {
        std::string file(path);
        return handle->model->saveModelToFile(file) ? 0 : algorithm_failed;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall ismModelNumberOfClasses(void* model)
{
    auto* handle = static_cast<IsmModelHandle*>(model);
    return handle && handle->model ? static_cast<int>(handle->model->number_of_classes_) : -1;
}

PCL_CSHARP_EXPORT int __stdcall ismModelNumberOfVisualWords(void* model)
{
    auto* handle = static_cast<IsmModelHandle*>(model);
    return handle && handle->model ? static_cast<int>(handle->model->number_of_visual_words_) : -1;
}

PCL_CSHARP_EXPORT int __stdcall ismModelNumberOfClusters(void* model)
{
    auto* handle = static_cast<IsmModelHandle*>(model);
    return handle && handle->model ? static_cast<int>(handle->model->number_of_clusters_) : -1;
}

PCL_CSHARP_EXPORT int __stdcall ismModelDescriptorDimension(void* model)
{
    auto* handle = static_cast<IsmModelHandle*>(model);
    return handle && handle->model ? static_cast<int>(handle->model->descriptors_dimension_) : -1;
}

PCL_CSHARP_EXPORT void* __stdcall ismClassify(
    void* model, const Cloud* cloud, const void* normalsPointer, int classOfInterest, double featureRadius)
{
    auto* handle = static_cast<IsmModelHandle*>(model);
    const auto* normals = static_cast<const NormalCloud*>(normalsPointer);
    if (!handle || !handle->model || !cloud || !normals ||
        normals->size() != cloud->size() || classOfInterest < 0 ||
        !(featureRadius > 0.0) || !std::isfinite(featureRadius))
        return nullptr;

    try
    {
        pcl::ism::ImplicitShapeModelEstimation<153, pcl::PointXYZ, pcl::Normal> estimator;
        estimator.setFeatureEstimator(makeFeatureEstimator(featureRadius));

        Cloud::Ptr cloudCopy(new Cloud(*cloud));
        NormalCloud::Ptr normalCopy(new NormalCloud(*normals));
        auto votes = estimator.findObjects(handle->model, cloudCopy, normalCopy, classOfInterest);
        if (!votes)
            return nullptr;

        auto* result = new IsmVoteHandle;
        result->votes = votes;
        return result;
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void __stdcall ismVoteDestroy(void* votes)
{
    delete static_cast<IsmVoteHandle*>(votes);
}

PCL_CSHARP_EXPORT int __stdcall ismVoteCount(void* votes)
{
    auto* handle = static_cast<IsmVoteHandle*>(votes);
    return handle && handle->votes ? static_cast<int>(handle->votes->getNumberOfVotes()) : -1;
}

PCL_CSHARP_EXPORT int __stdcall ismVoteFindPeaks(
    void* votes, int classId, double radius, double sigma, float* output, int capacity)
{
    auto* handle = static_cast<IsmVoteHandle*>(votes);
    if (!handle || !handle->votes || classId < 0 || !(radius > 0.0) || !(sigma > 0.0) ||
        !std::isfinite(radius) || !std::isfinite(sigma) || capacity < 0 || (capacity > 0 && !output))
        return invalid_argument;

    try
    {
        std::vector<pcl::ISMPeak, Eigen::aligned_allocator<pcl::ISMPeak>> peaks;
        handle->votes->findStrongestPeaks(peaks, classId, radius, sigma);
        if (peaks.size() * 5 > static_cast<std::size_t>(capacity))
            return -static_cast<int>(peaks.size() * 5);

        for (const auto& peak : peaks)
        {
            *output++ = peak.x;
            *output++ = peak.y;
            *output++ = peak.z;
            *output++ = static_cast<float>(peak.density);
            *output++ = static_cast<float>(peak.class_id);
        }
        return static_cast<int>(peaks.size());
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT double __stdcall ismVoteDensity(
    void* votes, double x, double y, double z, double sigma)
{
    auto* handle = static_cast<IsmVoteHandle*>(votes);
    if (!handle || !handle->votes || !(sigma > 0.0) || !std::isfinite(sigma))
        return -1.0;

    try
    {
        return handle->votes->getDensityAtPoint(
            pcl::PointXYZ(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)), sigma);
    }
    catch (...)
    {
        return -1.0;
    }
}
