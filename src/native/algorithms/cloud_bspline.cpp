#include "pcl_csharp/cloud_api.h"
#include "mesh_handle.h"

#include <pcl/surface/on_nurbs/fitting_surface_pdm.h>
#include <pcl/surface/on_nurbs/fitting_curve_2d_pdm.h>
#include <pcl/surface/on_nurbs/fitting_curve_2d_tdm.h>
#include <pcl/surface/on_nurbs/fitting_curve_2d_sdm.h>
#include <pcl/surface/on_nurbs/fitting_curve_2d_apdm.h>
#include <pcl/surface/on_nurbs/fitting_curve_2d_asdm.h>
#include <pcl/surface/on_nurbs/triangulation.h>

#include <cmath>

namespace
{
    bool makeSurfaceData(
        const pcl::PointCloud<pcl::PointXYZ>* input,
        pcl::on_nurbs::NurbsDataSurface& data)
    {
        if (!input || input->empty())
            return false;

        for (const auto& point : input->points)
        {
            if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
                continue;
            data.interior.push_back(Eigen::Vector3d(point.x, point.y, point.z));
        }
        return !data.interior.empty();
    }

    pcl::on_nurbs::FittingSurface::Parameter makeSurfaceParameters(
        double interiorSmoothness, double interiorWeight,
        double boundarySmoothness, double boundaryWeight)
    {
        pcl::on_nurbs::FittingSurface::Parameter params;
        params.interior_smoothness = interiorSmoothness;
        params.interior_weight = interiorWeight;
        params.boundary_smoothness = boundarySmoothness;
        params.boundary_weight = boundaryWeight;
        return params;
    }
}

PCL_CSHARP_EXPORT void* __stdcall meshFitBSplineSurface(
    const pcl::PointCloud<pcl::PointXYZ>* input,
    int order, int refinement, int iterations, int meshResolution,
    double interiorSmoothness, double interiorWeight,
    double boundarySmoothness, double boundaryWeight)
{
    if (!input || order < 2 || refinement < 0 || iterations < 0 || meshResolution < 2 ||
        interiorSmoothness < 0.0 || interiorWeight < 0.0 ||
        boundarySmoothness < 0.0 || boundaryWeight < 0.0)
        return nullptr;

    try
    {
        pcl::on_nurbs::NurbsDataSurface data;
        if (!makeSurfaceData(input, data))
            return nullptr;

        const auto params = makeSurfaceParameters(
            interiorSmoothness, interiorWeight, boundarySmoothness, boundaryWeight);
        ON_NurbsSurface nurbs = pcl::on_nurbs::FittingSurface::initNurbsPCABoundingBox(order, &data);
        pcl::on_nurbs::FittingSurface fit(&data, nurbs);

        for (int i = 0; i < refinement; ++i)
        {
            fit.refine(0);
            fit.refine(1);
            fit.assemble(params);
            fit.solve();
        }
        for (int i = 0; i < iterations; ++i)
        {
            fit.assemble(params);
            fit.solve();
        }

        auto* handle = new MeshHandle;
        pcl::on_nurbs::Triangulation::convertSurface2PolygonMesh(
            fit.m_nurbs, handle->mesh, static_cast<unsigned>(meshResolution));
        return handle;
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void* __stdcall meshFitTrimmedBSplineSurface(
    const pcl::PointCloud<pcl::PointXYZ>* input,
    int order, int refinement, int iterations, int meshResolution,
    double interiorSmoothness, double interiorWeight,
    double boundarySmoothness, double boundaryWeight)
{
    if (!input || order < 2 || refinement < 0 || iterations < 0 || meshResolution < 2 ||
        interiorSmoothness < 0.0 || interiorWeight < 0.0 ||
        boundarySmoothness < 0.0 || boundaryWeight < 0.0)
        return nullptr;

    try
    {
        pcl::on_nurbs::NurbsDataSurface data;
        if (!makeSurfaceData(input, data))
            return nullptr;

        const auto params = makeSurfaceParameters(
            interiorSmoothness, interiorWeight, boundarySmoothness, boundaryWeight);
        ON_NurbsSurface nurbs = pcl::on_nurbs::FittingSurface::initNurbsPCABoundingBox(order, &data);
        pcl::on_nurbs::FittingSurface fit(&data, nurbs);

        for (int i = 0; i < refinement; ++i)
        {
            fit.refine(0);
            fit.refine(1);
            fit.assemble(params);
            fit.solve();
        }
        for (int i = 0; i < iterations; ++i)
        {
            fit.assemble(params);
            fit.solve();
        }

        pcl::on_nurbs::FittingCurve2dAPDM::FitParameter curveParams;
        curveParams.addCPsAccuracy = 5e-2;
        curveParams.addCPsIteration = 3;
        curveParams.maxCPs = 200;
        curveParams.accuracy = 1e-3;
        curveParams.iterations = 100;
        curveParams.param.closest_point_resolution = 0;
        curveParams.param.closest_point_weight = 1.0;
        curveParams.param.closest_point_sigma2 = 0.1;
        curveParams.param.interior_sigma2 = 0.00001;
        curveParams.param.smooth_concavity = 1.0;
        curveParams.param.smoothness = 1.0;

        pcl::on_nurbs::NurbsDataCurve2d curveData;
        curveData.interior = data.interior_param;
        curveData.interior_weight_function.push_back(true);
        ON_NurbsCurve curve = pcl::on_nurbs::FittingCurve2dAPDM::initNurbsCurve2D(
            order, curveData.interior);
        pcl::on_nurbs::FittingCurve2dASDM curveFit(&curveData, curve);
        curveFit.fitting(curveParams);

        auto* handle = new MeshHandle;
        pcl::on_nurbs::Triangulation::convertTrimmedSurface2PolygonMesh(
            fit.m_nurbs, curveFit.m_nurbs, handle->mesh, static_cast<unsigned>(meshResolution));
        return handle;
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT int __stdcall surfaceFitBSplineCurve2D(
    const pcl::PointCloud<pcl::PointXYZ>* input,
    int order, int controlPoints, int method, double smoothness, double rScale,
    int samples, float* output, int capacity)
{
    if (!input || order < 2 || controlPoints <= 0 || method < 0 || method > 4 ||
        smoothness < 0.0 || !(rScale > 0.0) || samples <= 0 || capacity < 0 ||
        (capacity > 0 && !output))
        return -1;

    try
    {
        pcl::on_nurbs::NurbsDataCurve2d data;
        for (const auto& point : input->points)
        {
            if (!std::isfinite(point.x) || !std::isfinite(point.y))
                continue;
            data.interior.push_back(Eigen::Vector2d(point.x, point.y));
        }
        if (data.interior.empty())
            return -1;

        ON_NurbsCurve curve = pcl::on_nurbs::FittingCurve2dPDM::initNurbsCurve2D(
            order, data.interior, controlPoints);
        ON_NurbsCurve fitted = curve;

        if (method <= 2)
        {
            pcl::on_nurbs::FittingCurve2dPDM::Parameter params;
            params.smoothness = smoothness;
            params.rScale = rScale;

            if (method == 0)
            {
                pcl::on_nurbs::FittingCurve2dPDM fit(&data, curve);
                fit.assemble(params);
                fit.solve();
                fitted = fit.m_nurbs;
            }
            else if (method == 1)
            {
                pcl::on_nurbs::FittingCurve2dTDM fit(&data, curve);
                fit.assemble(params);
                fit.solve();
                fitted = fit.m_nurbs;
            }
            else
            {
                pcl::on_nurbs::FittingCurve2dSDM fit(&data, curve);
                fit.assemble(params);
                fit.solve();
                fitted = fit.m_nurbs;
            }
        }
        else
        {
            pcl::on_nurbs::FittingCurve2dAPDM::Parameter params;
            params.smoothness = smoothness;
            params.rScale = rScale;

            if (method == 3)
            {
                pcl::on_nurbs::FittingCurve2dAPDM fit(&data, curve);
                fit.assemble(params);
                fit.solve();
                fitted = fit.m_nurbs;
            }
            else if (method == 4)
            {
                pcl::on_nurbs::FittingCurve2dASDM fit(&data, curve);
                fit.assemble(params);
                fit.solve();
                fitted = fit.m_nurbs;
            }
            else
            {
                return -1;
            }
        }

        pcl::PointCloud<pcl::PointXYZRGB>::Ptr sampled(new pcl::PointCloud<pcl::PointXYZRGB>);
        pcl::on_nurbs::Triangulation::convertCurve2PointCloud(
            fitted, sampled, static_cast<unsigned>(samples));

        const int required = static_cast<int>(sampled->size()) * 3;
        if (capacity < required)
            return -required;
        for (std::size_t i = 0; i < sampled->size(); ++i)
        {
            output[i * 3] = sampled->points[i].x;
            output[i * 3 + 1] = sampled->points[i].y;
            output[i * 3 + 2] = sampled->points[i].z;
        }
        return static_cast<int>(sampled->size());
    }
    catch (...)
    {
        return -1;
    }
}
