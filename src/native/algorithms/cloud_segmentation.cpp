#include "cloud_algorithms.h"

#include <pcl/segmentation/progressive_morphological_filter.h>

using namespace pcl_csharp;

PCL_CSHARP_EXPORT int __stdcall cloudExtractGroundIndices(
    const Cloud* input, float cell_size, int max_window_size, float slope, float initial_distance,
    float max_distance, int* output_indices, int index_capacity)
{
    if (!input || index_capacity < 0 || input->size() != static_cast<std::size_t>(index_capacity) ||
        (index_capacity != 0 && !output_indices) || !hasFinitePoints(*input))
        return invalid_argument;
    if (index_capacity == 0)
        return 0;

    try
    {
        pcl::ProgressiveMorphologicalFilter<pcl::PointXYZ> filter;
        filter.setInputCloud(view(input));
        filter.setCellSize(cell_size);
        filter.setMaxWindowSize(max_window_size);
        filter.setSlope(slope);
        filter.setInitialDistance(initial_distance);
        filter.setMaxDistance(max_distance);

        pcl::Indices ground;
        filter.extract(ground);
        if (ground.size() > static_cast<std::size_t>(index_capacity))
            return algorithm_failed;
        std::copy(ground.begin(), ground.end(), output_indices);
        return static_cast<int>(ground.size());
    }
    catch (...)
    {
        return algorithm_failed;
    }
}
