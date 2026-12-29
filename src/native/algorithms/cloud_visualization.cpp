#include "pcl_csharp/cloud_api.h"

#include <pcl/visualization/cloud_viewer.h>
#include <pcl/visualization/pcl_plotter.h>
#include <vtkAutoInit.h>
#include <vtkCamera.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>
#include <vtkRendererCollection.h>

#include <cmath>
#include <deque>
#include <stdexcept>
#include <vector>

VTK_MODULE_INIT(vtkRenderingContextOpenGL2);

namespace
{
    using namespace pcl_csharp;
    using namespace pcl::visualization;
    using RgbCloud = pcl::PointCloud<pcl::PointXYZRGB>;
    using RgbaCloud = pcl::PointCloud<pcl::PointXYZRGBA>;
    using Normals = pcl::PointCloud<pcl::Normal>;

    // PCL 1.15.1 can report wasStopped() before a chart has received any close
    // request. Track the actual interactor exit instead of reading that flag.
    struct Chart final : PCLPlotter
    {
        bool stopped = false;
        vtkSmartPointer<vtkRenderWindowInteractor> interactor;
        unsigned long observer;

        explicit Chart(const char* title) : PCLPlotter(title), interactor(getRenderWindow()->GetInteractor())
        {
            if (!interactor) throw std::runtime_error("No chart interactor");
            observer = interactor->AddObserver(vtkCommand::ExitEvent, this, &Chart::onExit, 1.0f);
        }

        void onExit() { stopped = true; }
        ~Chart() { interactor->RemoveObserver(observer); }
    };

    // Don't call user code from inside VTK's interactor. Drain input after spinOnce.
    struct Input
    {
        int type, button, x, y;
        char key[64];
    };

    struct Scene
    {
        std::deque<Input> input;
        PCLVisualizer viewer;

        explicit Scene(const char* title) : viewer(title)
        {
            viewer.registerKeyboardCallback([this](const KeyboardEvent& e) {
                Input item{0, e.keyDown() ? 1 : 0};
                const auto& key = e.getKeySym();
                key.copy(item.key, sizeof(item.key) - 1);
                input.push_back(item);
            });
            viewer.registerMouseCallback([this](const MouseEvent& e) {
                input.push_back({e.getType(), e.getButton(), static_cast<int>(e.getX()), static_cast<int>(e.getY())});
            });
        }
    };

    template<typename T>
    T* create(const char* title)
    {
        try { return title ? new T(title) : nullptr; }
        catch (...) { return nullptr; }
    }

    template<typename T, typename F>
    int invokeWindow(T* window, F action)
    {
        if (!window) return invalid_argument;
        try { return action(*window); }
        catch (...) { return algorithm_failed; }
    }

    // Viewers may retain the data after the managed caller disposes its cloud.
    template<typename T>
    typename pcl::PointCloud<T>::Ptr snapshot(const pcl::PointCloud<T>& cloud)
    {
        auto result = cloud.makeShared();
        if (static_cast<std::size_t>(result->width) * result->height != result->size())
        {
            result->width = static_cast<std::uint32_t>(result->size());
            result->height = 1;
        }
        return result;
    }
}

PCL_CSHARP_EXPORT Scene* __stdcall visualizerCreate(const char* title) { return create<Scene>(title); }
PCL_CSHARP_EXPORT void __stdcall visualizerDestroy(Scene* scene) { delete scene; }

PCL_CSHARP_EXPORT int __stdcall visualizerSpinOnce(Scene* scene, int milliseconds, int redraw)
{
    return invokeWindow(scene, [&](Scene& s) {
        if (!s.viewer.wasStopped()) s.viewer.spinOnce(milliseconds, redraw != 0);
        return s.viewer.wasStopped();
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerReadInput(Scene* scene, Input* item)
{
    if (!scene || !item) return invalid_argument;
    if (scene->input.empty()) return 0;
    *item = scene->input.front();
    scene->input.pop_front();
    return 1;
}

PCL_CSHARP_EXPORT int __stdcall visualizerViewport(Scene* scene, double x0, double y0, double x1, double y1)
{
    return invokeWindow(scene, [&](Scene& s) {
        int viewport = 0;
        s.viewer.createViewPort(x0, y0, x1, y1, viewport);
        return viewport;
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerBackground(Scene* scene, double r, double g, double b, int viewport)
{
    return invokeWindow(scene, [&](Scene& s) {
        s.viewer.setBackgroundColor(r, g, b, viewport);
        return 0;
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerAxes(Scene* scene, double scale, const char* id, int viewport)
{
    if (!id) return invalid_argument;
    return invokeWindow(scene, [&](Scene& s) {
        s.viewer.addCoordinateSystem(scale, id, viewport);
        return 0;
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerResetCamera(Scene* scene)
{
    return invokeWindow(scene, [](Scene& s) { s.viewer.resetCamera(); return 0; });
}

PCL_CSHARP_EXPORT int __stdcall visualizerCamera(Scene* scene, double x, double y, double z,
    double targetX, double targetY, double targetZ, double upX, double upY, double upZ, int viewport)
{
    return invokeWindow(scene, [&](Scene& s) {
        s.viewer.setCameraPosition(x, y, z, targetX, targetY, targetZ, upX, upY, upZ, viewport);
        return 0;
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerCameraPose(Scene* scene, int viewport, float* output)
{
    if (viewport < 0 || !output) return invalid_argument;
    return invokeWindow(scene, [&](Scene& s) {
        auto renderers = s.viewer.getRendererCollection();
        auto* renderer = static_cast<vtkRenderer*>(renderers->GetItemAsObject(viewport));
        if (!renderer) return invalid_argument;

        vtkCamera* camera = renderer->GetActiveCamera();
        const Eigen::Map<const Eigen::Vector3d> position(camera->GetPosition());
        const Eigen::Map<const Eigen::Vector3d> target(camera->GetFocalPoint());
        const Eigen::Map<const Eigen::Vector3d> up(camera->GetViewUp());
        const Eigen::Vector3d direction = target - position;
        const double distance = direction.norm();
        if (!(distance > 0) || !std::isfinite(distance)) return invalid_argument;

        // Match the RangeImage camera frame, with right, down and forward as the local axes.
        const Eigen::Vector3d forward = direction / distance;
        const Eigen::Vector3d right = forward.cross(up);
        const double rightLength = right.norm();
        if (!(rightLength > 1e-12) || !std::isfinite(rightLength)) return invalid_argument;

        Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
        pose.block<3, 1>(0, 0) = (right / rightLength).cast<float>();
        pose.block<3, 1>(0, 1) = forward.cross(right / rightLength).cast<float>();
        pose.block<3, 1>(0, 2) = forward.cast<float>();
        pose.block<3, 1>(0, 3) = position.cast<float>();
        if (!pose.allFinite()) return invalid_argument;
        Eigen::Map<Eigen::Matrix<float, 4, 4, Eigen::RowMajor>> rowMajor(output);
        rowMajor = pose;
        return 0;
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerCloud(Scene* scene, const Cloud* cloud,
    const char* id, int viewport, int update)
{
    if (!cloud || cloud->empty() || !id) return invalid_argument;
    return invokeWindow(scene, [&](Scene& s) {
        auto copy = snapshot(*cloud);
        return update ? s.viewer.updatePointCloud<pcl::PointXYZ>(copy, id)
                      : s.viewer.addPointCloud<pcl::PointXYZ>(copy, id, viewport);
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerRgbCloud(Scene* scene, const RgbCloud* cloud,
    const char* id, int viewport, int update)
{
    if (!cloud || cloud->empty() || !id) return invalid_argument;
    return invokeWindow(scene, [&](Scene& s) {
        auto copy = snapshot(*cloud);
        PointCloudColorHandlerRGBField<pcl::PointXYZRGB> rgb(copy);
        return update ? s.viewer.updatePointCloud<pcl::PointXYZRGB>(copy, rgb, id)
                      : s.viewer.addPointCloud<pcl::PointXYZRGB>(copy, rgb, id, viewport);
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerNormals(Scene* scene, const Cloud* cloud, const Normals* normals,
    int level, float scale, const char* id, int viewport)
{
    if (!cloud || !normals || cloud->empty() || cloud->size() != normals->size() || level < 1 || !id)
        return invalid_argument;
    return invokeWindow(scene, [&](Scene& s) {
        return s.viewer.addPointCloudNormals<pcl::PointXYZ, pcl::Normal>(
            snapshot(*cloud), snapshot(*normals), level, scale, id, viewport);
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerPointSize(Scene* scene, double size, const char* id, int viewport)
{
    if (!id) return invalid_argument;
    return invokeWindow(scene, [&](Scene& s) {
        return s.viewer.setPointCloudRenderingProperties(PCL_VISUALIZER_POINT_SIZE, size, id, viewport);
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerPointColor(Scene* scene, double r, double g, double b,
    const char* id, int viewport)
{
    if (!id) return invalid_argument;
    return invokeWindow(scene, [&](Scene& s) {
        return s.viewer.setPointCloudRenderingProperties(PCL_VISUALIZER_COLOR, r, g, b, id, viewport);
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerRemove(Scene* scene, const char* id, int viewport, int shape)
{
    return invokeWindow(scene, [&](Scene& s) {
        if (shape) return id ? s.viewer.removeShape(id, viewport) : s.viewer.removeAllShapes(viewport);
        return id ? s.viewer.removePointCloud(id, viewport) : s.viewer.removeAllPointClouds(viewport);
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerText(Scene* scene, const char* text, int x, int y,
    const char* id, int viewport, int update)
{
    if (!id || !text) return invalid_argument;
    return invokeWindow(scene, [&](Scene& s) {
        return update ? s.viewer.updateText(text, x, y, id) : s.viewer.addText(text, x, y, id, viewport);
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerLine(Scene* scene, float x, float y, float z,
    float x2, float y2, float z2, const char* id, int viewport)
{
    if (!id) return invalid_argument;
    return invokeWindow(scene, [&](Scene& s) {
        return s.viewer.addLine(pcl::PointXYZ(x, y, z), pcl::PointXYZ(x2, y2, z2), id, viewport);
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerSphere(Scene* scene, float x, float y, float z,
    double radius, const char* id, int viewport)
{
    if (!id) return invalid_argument;
    return invokeWindow(scene, [&](Scene& s) {
        return s.viewer.addSphere(pcl::PointXYZ(x, y, z), radius, id, viewport);
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerPlane(Scene* scene, float a, float b, float c, float d,
    const char* id, int viewport)
{
    if (!id || (a == 0 && b == 0 && c == 0)) return invalid_argument;
    return invokeWindow(scene, [&](Scene& s) {
        pcl::ModelCoefficients model;
        model.values = {a, b, c, d};
        return s.viewer.addPlane(model, id, viewport);
    });
}

PCL_CSHARP_EXPORT int __stdcall visualizerCone(Scene* scene, float x, float y, float z,
    float dx, float dy, float dz, float angle, const char* id, int viewport)
{
    if (!id || (dx == 0 && dy == 0 && dz == 0)) return invalid_argument;
    return invokeWindow(scene, [&](Scene& s) {
        pcl::ModelCoefficients model;
        model.values = {x, y, z, dx, dy, dz, angle};
        return s.viewer.addCone(model, id, viewport);
    });
}

PCL_CSHARP_EXPORT CloudViewer* __stdcall cloudViewerCreate(const char* title) { return create<CloudViewer>(title); }
PCL_CSHARP_EXPORT void __stdcall cloudViewerDestroy(CloudViewer* viewer) { delete viewer; }

PCL_CSHARP_EXPORT int __stdcall cloudViewerShow(CloudViewer* viewer, const Cloud* cloud,
    const RgbCloud* rgb, const char* id)
{
    if ((!cloud && !rgb) || (cloud && cloud->empty()) || (rgb && rgb->empty()) || !id)
        return invalid_argument;
    return invokeWindow(viewer, [&](CloudViewer& v) {
        if (v.wasStopped(0)) return 0;
        if (cloud) v.showCloud(snapshot(*cloud), id);
        else v.showCloud(snapshot(*rgb), id);
        return 1;
    });
}

PCL_CSHARP_EXPORT int __stdcall cloudViewerStopped(CloudViewer* viewer, int milliseconds)
{
    return invokeWindow(viewer, [&](CloudViewer& v) { return v.wasStopped(milliseconds); });
}

PCL_CSHARP_EXPORT int __stdcall cloudViewerShowRgba(CloudViewer* viewer, const RgbaCloud* cloud, const char* id)
{
    if (!cloud || cloud->empty() || !id) return invalid_argument;
    return invokeWindow(viewer, [&](CloudViewer& v) {
        if (v.wasStopped(0)) return 0;
        // PCL CloudViewer's PointXYZRGBA overload uses its RGB color handler.
        v.showCloud(snapshot(*cloud), id);
        return 1;
    });
}

PCL_CSHARP_EXPORT Chart* __stdcall plotterCreate(const char* title) { return create<Chart>(title); }
PCL_CSHARP_EXPORT void __stdcall plotterDestroy(Chart* plotter) { delete plotter; }

PCL_CSHARP_EXPORT int __stdcall plotterAddData(Chart* plotter, const double* x, const double* y,
    int count, const char* name)
{
    if (!x || !y || count <= 0 || !name) return invalid_argument;
    return invokeWindow(plotter, [&](PCLPlotter& p) {
        p.addPlotData(x, y, count, name);
        return 0;
    });
}

PCL_CSHARP_EXPORT int __stdcall plotterHistogram(Chart* plotter, const double* values,
    int count, int bins, const char* name)
{
    if (!values || count <= 0 || bins < 1 || !name) return invalid_argument;
    return invokeWindow(plotter, [&](PCLPlotter& p) {
        p.addHistogramData(std::vector<double>(values, values + count), bins, name);
        return 0;
    });
}

PCL_CSHARP_EXPORT int __stdcall plotterLabels(Chart* plotter, const char* title,
    const char* x, const char* y, int legend)
{
    if (!title || !x || !y) return invalid_argument;
    return invokeWindow(plotter, [&](PCLPlotter& p) {
        p.setTitle(title);
        p.setXTitle(x);
        p.setYTitle(y);
        p.setShowLegend(legend != 0);
        return 0;
    });
}

PCL_CSHARP_EXPORT int __stdcall plotterClear(Chart* plotter)
{
    return invokeWindow(plotter, [](PCLPlotter& p) { p.clearPlots(); return 0; });
}

PCL_CSHARP_EXPORT int __stdcall plotterSpinOnce(Chart* plotter, int milliseconds)
{
    return invokeWindow(plotter, [&](Chart& p) {
        p.spinOnce(milliseconds);
        return p.stopped;
    });
}
