#include "cloud_algorithms.h"

#include <cmath>
#include <limits>
#include <memory>
#include <pcl/common/io.h>
#include <pcl/search/kdtree.h>
#include <pcl/surface/concave_hull.h>
#include <pcl/surface/convex_hull.h>
#include <pcl/surface/mls.h>
#include <type_traits>
#include <vector>

using namespace pcl_csharp;

struct pcl_csharp::HullFaces
{
    std::vector<pcl::Vertices> polygons;
};

namespace
{
    template <typename Hull>
    void reconstructHull(Hull& hull, const Cloud::ConstPtr& source, int dimension,
        Cloud& vertices, std::vector<pcl::Vertices>& faces)
    {
        hull.setInputCloud(source);
        if (dimension != 0)
            hull.setDimension(dimension);
        hull.reconstruct(vertices, faces);
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudReconstructHull(
    const Cloud* input, Cloud* output, int dimension, double alpha, HullFaces** faces)
{
    if (!faces)
        return invalid_argument;
    *faces = nullptr;
    if (!input || !output || input->size() < (dimension == 3 ? 4u : 3u) || !hasFinitePoints(*input))
        return invalid_argument;

    try
    {
        const auto source = view(input);
        auto polygons = std::make_unique<HullFaces>();
        Cloud vertices;
        if (alpha > 0.0)
        {
            pcl::ConcaveHull<pcl::PointXYZ> hull;
            hull.setAlpha(alpha);
            reconstructHull(hull, source, dimension, vertices, polygons->polygons);
        }
        else
        {
            pcl::ConvexHull<pcl::PointXYZ> hull;
            reconstructHull(hull, source, dimension, vertices, polygons->polygons);
        }

        if (polygons->polygons.size() > static_cast<std::size_t>((std::numeric_limits<int>::max)()))
            return algorithm_failed;
        const auto face_count = static_cast<int>(polygons->polygons.size());
        *output = std::move(vertices);
        *faces = polygons.release();
        return face_count;
    }
    catch (...)
    {
        return algorithm_failed;
    }
}

PCL_CSHARP_EXPORT void __stdcall cloudFreeHullFaces(HullFaces* faces)
{
    delete faces;
}

PCL_CSHARP_EXPORT int __stdcall cloudHullFaceSize(const HullFaces* faces, int index)
{
    if (!faces || index < 0 || static_cast<std::size_t>(index) >= faces->polygons.size())
        return invalid_argument;
    const auto size = faces->polygons[index].vertices.size();
    if (size > static_cast<std::size_t>((std::numeric_limits<int>::max)()))
        return algorithm_failed;
    return static_cast<int>(size);
}

PCL_CSHARP_EXPORT int __stdcall cloudCopyHullFace(const HullFaces* faces, int index, int* output, int count)
{
    const int size = cloudHullFaceSize(faces, index);
    if (size < 0 || size != count || (count != 0 && !output))
        return invalid_argument;
    if (count != 0)
    {
        const auto& vertices = faces->polygons[index].vertices;
        std::copy(vertices.begin(), vertices.end(), output);
    }
    return 0;
}

namespace
{
    template <typename PointOut>
    int smoothCloud(const Cloud* input, pcl::PointCloud<PointOut>* output, double radius, int polynomial_order)
    {
        // PCL multiplies (order + 1) * (order + 2) using a signed int.
        if (!input || !output || !std::isfinite(radius) || radius <= 0 ||
            polynomial_order < 1 || polynomial_order > 46339 || !hasFinitePoints(*input))
            return invalid_argument;

        return writeCloud(input, output, [&](const Cloud::ConstPtr& source, pcl::PointCloud<PointOut>& result)
        {
            if (source->empty())
            {
                pcl::copyPointCloud(*source, result);
                return;
            }

            pcl::MovingLeastSquares<pcl::PointXYZ, PointOut> smoother;
            smoother.setInputCloud(source);
            smoother.setSearchRadius(radius);
            smoother.setPolynomialOrder(polynomial_order);
            smoother.setComputeNormals(std::is_same<PointOut, pcl::PointNormal>::value);
            smoother.process(result);
        });
    }
}

PCL_CSHARP_EXPORT int __stdcall cloudMovingLeastSquares(
    const Cloud* input, Cloud* output, double radius, int polynomial_order)
{
    return smoothCloud(input, output, radius, polynomial_order);
}

PCL_CSHARP_EXPORT int __stdcall cloudMovingLeastSquaresWithNormals(
    const Cloud* input, pcl::PointCloud<pcl::PointNormal>* output, double radius, int polynomial_order)
{
    return smoothCloud(input, output, radius, polynomial_order);
}
