#include "pcl_csharp/cloud_api.h"

#include <vtkActor.h>
#include <vtkAutoInit.h>
#include <vtkCamera.h>
#include <vtkCellArray.h>
#include <vtkImageActor.h>
#include <vtkImageData.h>
#include <vtkIntArray.h>
#include <vtkMatrix4x4.h>
#include <vtkPointData.h>
#include <vtkPropCollection.h>
#include <vtkUnsignedCharArray.h>
#include <vtkInteractorStyleImage.h>
#include <vtkInteractorStyleTrackballCamera.h>
#include <vtkNew.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkPolyDataReader.h>
#include <vtkProperty.h>
#include <vtkRenderer.h>
#include <vtkWin32OpenGLRenderWindow.h>
#include <vtkWin32RenderWindowInteractor.h>
#include <vtkXMLPolyDataReader.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <map>

VTK_MODULE_INIT(vtkRenderingOpenGL2);

namespace
{
    struct View
    {
        vtkNew<vtkWin32OpenGLRenderWindow> window;
        vtkNew<vtkRenderer> renderer;
        vtkNew<vtkWin32RenderWindowInteractor> interactor;
        vtkNew<vtkInteractorStyleTrackballCamera> trackball;
        vtkNew<vtkInteractorStyleImage> imageStyle;
        vtkNew<vtkUnsignedCharArray> pixels;
        std::map<int, vtkSmartPointer<vtkActor>> layers;
        bool isImage = false;

        // WPF owns the message loop. VTK's Q/E shortcuts must not post WM_QUIT.
        void ignoreExit() {}

        ~View()
        {
            interactor->Disable();
            interactor->SetRenderWindow(nullptr);
            window->Finalize();
        }

        void reset()
        {
            auto* camera = renderer->GetActiveCamera();
            camera->SetFocalPoint(0, 0, 0);
            camera->SetPosition(0, 0, 1);
            camera->SetViewUp(0, 1, 0);
            renderer->ResetCamera();
            window->Render();
        }

        void setStyle(bool image)
        {
            isImage = image;
            renderer->GetActiveCamera()->SetParallelProjection(image);
            if (image)
                interactor->SetInteractorStyle(imageStyle);
            else
                interactor->SetInteractorStyle(trackball);
        }

        void clear()
        {
            renderer->RemoveAllViewProps();
            layers.clear();
            setStyle(false);
        }

        void display(vtkProp* prop, bool image)
        {
            clear();
            renderer->AddViewProp(prop);
            setStyle(image);
            reset();
        }

        bool showGeometry(vtkPolyData* data, int layer = 0, int color = 0x78D4F5)
        {
            if (!data || !data->GetNumberOfPoints())
                return false;
            if (!data->GetNumberOfCells())
            {
                vtkNew<vtkCellArray> vertices;
                for (vtkIdType i = 0; i < data->GetNumberOfPoints(); ++i)
                    vertices->InsertNextCell(1, &i);
                data->SetVerts(vertices);
            }
            vtkNew<vtkPolyDataMapper> mapper;
            mapper->SetInputData(data);
            mapper->SetScalarRange(data->GetScalarRange());
            vtkNew<vtkActor> actor;
            actor->SetMapper(mapper);
            actor->GetProperty()->SetColor(((color >> 16) & 255) / 255.0,
                ((color >> 8) & 255) / 255.0, (color & 255) / 255.0);
            actor->GetProperty()->SetPointSize(3);
            if (layer == 0 || layers.empty())
                display(actor, false);
            else
            {
                auto existing = layers.find(layer);
                if (existing != layers.end())
                    renderer->RemoveActor(existing->second);
                renderer->AddActor(actor);
                renderer->ResetCameraClippingRange();
                window->Render();
            }
            layers[layer] = actor;
            return true;
        }
    };
}

PCL_CSHARP_EXPORT View* __stdcall vtkViewCreate(HWND parent, int width, int height)
{
    try
    {
        auto view = std::make_unique<View>();
        if (parent)
            view->window->SetParentId(parent);
        else
        {
            view->window->SetOffScreenRendering(1);
            view->interactor->InstallMessageProcOff();
        }
        view->window->SetSize(width, height);
        view->window->SetMultiSamples(0);
        view->renderer->SetBackground(0.065, 0.075, 0.11);
        view->window->AddRenderer(view->renderer);
        view->interactor->SetRenderWindow(view->window);
        view->interactor->AddObserver(vtkCommand::ExitEvent, view.get(), &View::ignoreExit);
        view->interactor->Initialize();
        view->setStyle(false);
        if (!view->window->GetWindowId())
            return nullptr;
        return view.release();
    }
    catch (...) { return nullptr; }
}

PCL_CSHARP_EXPORT void __stdcall vtkViewDestroy(View* view)
{
    delete view;
}

PCL_CSHARP_EXPORT void __stdcall vtkViewResize(View* view, int width, int height)
{
    view->interactor->UpdateSize(width, height);
    view->window->Render();
}

PCL_CSHARP_EXPORT void __stdcall vtkViewReset(View* view)
{
    view->reset();
}

PCL_CSHARP_EXPORT void __stdcall vtkViewClear(View* view)
{
    view->clear();
    view->window->Render();
}

PCL_CSHARP_EXPORT int __stdcall vtkViewCloudLayer(View* view, const pcl_csharp::Cloud* cloud, int layer, int color)
{
    try
    {
        vtkNew<vtkPoints> points;
        points->Allocate(static_cast<vtkIdType>(cloud->size()));
        vtkNew<vtkIntArray> sourceIds;
        sourceIds->SetName("PclSourceIndex");
        for (std::size_t i = 0; i < cloud->size(); ++i)
        {
            const auto& point = (*cloud)[i];
            if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z))
            {
                points->InsertNextPoint(point.x, point.y, point.z);
                sourceIds->InsertNextValue(static_cast<int>(i));
            }
        }
        vtkNew<vtkPolyData> data;
        data->SetPoints(points);
        data->GetPointData()->AddArray(sourceIds);
        return view->showGeometry(data, layer, color) ? 0 : pcl_csharp::invalid_argument;
    }
    catch (...) { return pcl_csharp::algorithm_failed; }
}

PCL_CSHARP_EXPORT int __stdcall vtkViewCloud(View* view, const pcl_csharp::Cloud* cloud)
{
    return vtkViewCloudLayer(view, cloud, 0, 0x78D4F5);
}

PCL_CSHARP_EXPORT void __stdcall vtkViewCopyScene(View* target, View* source)
{
    target->layers = source->layers;
    target->setStyle(source->isImage);
    auto* props = source->renderer->GetViewProps();
    props->InitTraversal();
    while (auto* prop = props->GetNextProp())
        target->renderer->AddViewProp(prop);
    target->renderer->GetActiveCamera()->DeepCopy(source->renderer->GetActiveCamera());
    target->window->Render();
}

PCL_CSHARP_EXPORT int __stdcall vtkViewLayerVisibility(View* view, int id, int visible)
{
    auto item = view->layers.find(id);
    if (item == view->layers.end()) return 0;
    if (visible < 0)
    {
        view->renderer->RemoveActor(item->second);
        view->layers.erase(item);
    }
    else
        item->second->SetVisibility(visible);
    view->renderer->ResetCameraClippingRange();
    view->window->Render();
    return 1;
}

PCL_CSHARP_EXPORT int __stdcall vtkViewReadFrame(View* view, unsigned char* output, int width, int height, int stride)
{
    const auto* size = view->window->GetSize();
    if (!output || size[0] != width || size[1] != height || stride < width * 4)
        return pcl_csharp::invalid_argument;
    if (!view->window->GetRGBACharPixelData(0, 0, width - 1, height - 1, 0, view->pixels))
        return pcl_csharp::algorithm_failed;
    // OpenGL is bottom-up RGBA. WPF's Bgr32 buffer is top-down.
    const auto* src = view->pixels->GetPointer(0);
    for (int y = height - 1; y >= 0; --y)
    {
        auto* row = output + static_cast<std::size_t>(y) * stride;
        for (int x = 0; x < width; ++x, src += 4, row += 4)
        {
            row[0] = src[2];
            row[1] = src[1];
            row[2] = src[0];
            row[3] = 255;
        }
    }
    return 0;
}

PCL_CSHARP_EXPORT void __stdcall vtkViewMouse(View* view, int action, int x, int y, int ctrl, int shift)
{
    auto* input = view->interactor.GetPointer();
    input->SetEventInformationFlipY(x, y, ctrl, shift);
    switch (action)
    {
        case 0: input->MouseMoveEvent(); break;
        case 1: input->LeftButtonPressEvent(); break;
        case 2: input->LeftButtonReleaseEvent(); break;
        case 3: input->MiddleButtonPressEvent(); break;
        case 4: input->MiddleButtonReleaseEvent(); break;
        case 5: input->RightButtonPressEvent(); break;
        case 6: input->RightButtonReleaseEvent(); break;
        case 7: input->MouseWheelForwardEvent(); break;
        case 8: input->MouseWheelBackwardEvent(); break;
    }
}

struct SelectedPoint
{
    int layer, index;
    double x, y, z;
};

// Project once per selection. Rectangle selection includes occluded points.
PCL_CSHARP_EXPORT int __stdcall vtkViewSelect(View* view, double left, double top, double right,
    double bottom, int nearest, SelectedPoint* output, int capacity)
{
    const auto* size = view->window->GetSize();
    auto* camera = view->renderer->GetActiveCamera();
    auto* matrix = camera->GetCompositeProjectionTransformMatrix(view->renderer->GetTiledAspectRatio(), 0, 1);
    int count = 0;
    double bestDistance = 1.0;
    double bestDepth = 1.0;
    for (const auto& [id, actor] : view->layers)
    {
        if (!actor->GetVisibility()) continue;
        auto* data = vtkPolyDataMapper::SafeDownCast(actor->GetMapper())->GetInput();
        auto* ids = vtkIntArray::SafeDownCast(data->GetPointData()->GetArray("PclSourceIndex"));
        for (vtkIdType i = 0; i < data->GetNumberOfPoints(); ++i)
        {
            double point[4] = {0, 0, 0, 1}, clip[4];
            data->GetPoint(i, point);
            matrix->MultiplyPoint(point, clip);
            if (!(clip[3] > 0 && clip[2] >= 0 && clip[2] <= clip[3])) continue;
            const double x = (1 + clip[0] / clip[3]) * size[0] / 2;
            const double y = (1 - clip[1] / clip[3]) * size[1] / 2;
            if (!(x >= left && x <= right && y >= top && y <= bottom)) continue;
            if (nearest)
            {
                const double dx = (2 * x - left - right) / (right - left);
                const double dy = (2 * y - top - bottom) / (bottom - top);
                const double distance = dx * dx + dy * dy;
                const double depth = clip[2] / clip[3];
                if (distance > bestDistance || (distance == bestDistance && depth >= bestDepth)) continue;
                bestDistance = distance;
                bestDepth = depth;
                count = 0;
            }
            if (count < capacity)
                output[count] = {id, ids ? ids->GetValue(i) : static_cast<int>(i), point[0], point[1], point[2]};
            ++count;
        }
    }
    return count;
}

PCL_CSHARP_EXPORT int __stdcall vtkViewLoad(View* view, const char* path, int xml)
{
    try
    {
        auto read = [&](auto reader) {
            reader->SetFileName(path);
            reader->Update();
            return !reader->GetErrorCode() && view->showGeometry(reader->GetOutput());
        };
        const bool loaded = xml ? read(vtkNew<vtkXMLPolyDataReader>{}) : read(vtkNew<vtkPolyDataReader>{});
        return loaded ? 0 : pcl_csharp::invalid_argument;
    }
    catch (...) { return pcl_csharp::algorithm_failed; }
}

PCL_CSHARP_EXPORT int __stdcall vtkViewRange(View* view, const float* ranges, int width, int height)
{
    try
    {
        float low = std::numeric_limits<float>::infinity();
        float high = -low;
        for (int i = 0; i < width * height; ++i)
        {
            if (!std::isfinite(ranges[i])) continue;
            low = std::min(low, ranges[i]);
            high = std::max(high, ranges[i]);
        }
        if (high < low) return pcl_csharp::invalid_argument;
        vtkNew<vtkImageData> image;
        image->SetDimensions(width, height, 1);
        image->AllocateScalars(VTK_UNSIGNED_CHAR, 1);
        // PCL's first row is at the top, VTK's is at the bottom.
        for (int y = 0; y < height; ++y)
        {
            auto* row = static_cast<unsigned char*>(image->GetScalarPointer(0, height - 1 - y, 0));
            for (int x = 0; x < width; ++x)
            {
                const float value = ranges[y * width + x];
                if (!std::isfinite(value))
                    row[x] = 0;
                else
                    row[x] = high == low ? 255 : static_cast<unsigned char>(255 - 223 * ((value - low) / (high - low)));
            }
        }
        vtkNew<vtkImageActor> actor;
        actor->SetInputData(image);
        actor->InterpolateOff();
        view->display(actor, true);
        return 0;
    }
    catch (...) { return pcl_csharp::algorithm_failed; }
}
