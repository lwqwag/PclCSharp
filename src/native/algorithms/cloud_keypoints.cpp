#include "cloud_algorithms.h"

#include <pcl/filters/uniform_sampling.h>

using namespace pcl_csharp;

PCL_CSHARP_EXPORT int __stdcall cloudUniformSampling(
    const Cloud* input, double radius, Cloud* output)
{
    if (!input || !output || !(radius > 0.0) || !std::isfinite(radius))
        return invalid_argument;

    try
    {
        pcl::UniformSampling<pcl::PointXYZ> sampler;
        sampler.setInputCloud(view(input));
        sampler.setRadiusSearch(radius);
        sampler.filter(*output);
        return 0;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudUniformSamplingIndices(
    const Cloud* input, double radius, int* indices, int capacity)
{
    if (!input || !indices || capacity < 0 || !(radius > 0.0) || !std::isfinite(radius))
        return invalid_argument;

    try
    {
        pcl::UniformSampling<pcl::PointXYZ> sampler;
        sampler.setInputCloud(view(input));
        sampler.setRadiusSearch(radius);

        pcl::Indices selected;
        sampler.filter(selected);
        if (selected.size() > static_cast<std::size_t>(capacity))
            return -static_cast<int>(selected.size());

        for (std::size_t i = 0; i < selected.size(); ++i)
            indices[i] = selected[i];
        return static_cast<int>(selected.size());
    }
    catch (...)
    {
        return algorithm_failed;
    }
}
