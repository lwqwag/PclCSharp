#include "pcl_csharp/cloud_api.h"

#include <pcl/PolygonMesh.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/conversions.h>
#include <pcl/io/obj_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/surface/gp3.h>

#include <vtkCellArray.h>
#include <vtkPolyData.h>
#include <vtkPoints.h>
#include <vtkSmartPointer.h>
#include <vtkSTLReader.h>
#include <vtkSTLWriter.h>

#include <cstdint>
#include <string>
#include <vector>

namespace
{
    struct MeshHandle
    {
        pcl::PolygonMesh mesh;
    };

    bool endsWith(const std::string& value, const char* suffix)
    {
        const std::string tail(suffix);
        return value.size() >= tail.size() &&
               value.compare(value.size() - tail.size(), tail.size(), tail) == 0;
    }

    bool loadStl(const std::string& path, pcl::PolygonMesh& mesh)
    {
        vtkSmartPointer<vtkSTLReader> reader = vtkSmartPointer<vtkSTLReader>::New();
        reader->SetFileName(path.c_str());
        reader->Update();

        vtkPolyData* data = reader->GetOutput();
        if (!data || !data->GetPoints() || data->GetNumberOfPoints() == 0)
            return false;

        pcl::PointCloud<pcl::PointXYZ> vertices;
        vtkPoints* points = data->GetPoints();
        vertices.points.reserve(static_cast<std::size_t>(points->GetNumberOfPoints()));
        for (vtkIdType i = 0; i < points->GetNumberOfPoints(); ++i)
        {
            double point[3] = {0.0, 0.0, 0.0};
            points->GetPoint(i, point);
            vertices.emplace_back(
                static_cast<float>(point[0]), static_cast<float>(point[1]), static_cast<float>(point[2]));
        }
        pcl::toPCLPointCloud2(vertices, mesh.cloud);

        mesh.polygons.clear();
        vtkCellArray* polygons = data->GetPolys();
        polygons->InitTraversal();
        vtkIdType count = 0;
        const vtkIdType* ids = nullptr;
        while (polygons->GetNextCell(count, ids))
        {
            pcl::Vertices polygon;
            polygon.vertices.reserve(static_cast<std::size_t>(count));
            for (vtkIdType i = 0; i < count; ++i)
                polygon.vertices.push_back(static_cast<std::uint32_t>(ids[i]));
            mesh.polygons.push_back(std::move(polygon));
        }
        return true;
    }

    bool saveStl(const std::string& path, const pcl::PolygonMesh& mesh, bool binary)
    {
        pcl::PointCloud<pcl::PointXYZ> vertices;
        pcl::fromPCLPointCloud2(mesh.cloud, vertices);

        vtkSmartPointer<vtkPoints> points = vtkSmartPointer<vtkPoints>::New();
        points->SetNumberOfPoints(static_cast<vtkIdType>(vertices.size()));
        for (std::size_t i = 0; i < vertices.size(); ++i)
            points->SetPoint(static_cast<vtkIdType>(i), vertices[i].x, vertices[i].y, vertices[i].z);

        vtkSmartPointer<vtkCellArray> cells = vtkSmartPointer<vtkCellArray>::New();
        for (const auto& polygon : mesh.polygons)
        {
            if (polygon.vertices.size() < 3)
                continue;
            for (std::size_t i = 1; i + 1 < polygon.vertices.size(); ++i)
            {
                cells->InsertNextCell(3);
                cells->InsertCellPoint(static_cast<vtkIdType>(polygon.vertices[0]));
                cells->InsertCellPoint(static_cast<vtkIdType>(polygon.vertices[i]));
                cells->InsertCellPoint(static_cast<vtkIdType>(polygon.vertices[i + 1]));
            }
        }

        vtkSmartPointer<vtkPolyData> data = vtkSmartPointer<vtkPolyData>::New();
        data->SetPoints(points);
        data->SetPolys(cells);

        vtkSmartPointer<vtkSTLWriter> writer = vtkSmartPointer<vtkSTLWriter>::New();
        writer->SetFileName(path.c_str());
        writer->SetInputData(data);
        if (binary)
            writer->SetFileTypeToBinary();
        else
            writer->SetFileTypeToASCII();
        return writer->Write() == 1;
    }
}

PCL_CSHARP_EXPORT void* __stdcall meshCreate()
{
    try
    {
        return new MeshHandle;
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void __stdcall meshDestroy(void* handle)
{
    delete static_cast<MeshHandle*>(handle);
}

PCL_CSHARP_EXPORT int __stdcall meshLoad(void* handle, const char* path)
{
    auto* mesh = static_cast<MeshHandle*>(handle);
    if (!mesh || !path)
        return pcl_csharp::invalid_argument;

    try
    {
        const std::string file(path);
        bool succeeded = false;
        if (endsWith(file, ".obj"))
            succeeded = pcl::io::loadOBJFile(file, mesh->mesh) == 0;
        else if (endsWith(file, ".ply"))
            succeeded = pcl::io::loadPLYFile(file, mesh->mesh) == 0;
        else if (endsWith(file, ".stl"))
            succeeded = loadStl(file, mesh->mesh);
        return succeeded ? 0 : pcl_csharp::algorithm_failed;
    }
    catch (...)
    {
        return pcl_csharp::algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall meshSave(void* handle, const char* path, int binary)
{
    auto* mesh = static_cast<MeshHandle*>(handle);
    if (!mesh || !path)
        return pcl_csharp::invalid_argument;

    try
    {
        const std::string file(path);
        bool succeeded = false;
        if (endsWith(file, ".obj"))
            succeeded = pcl::io::saveOBJFile(file, mesh->mesh) == 0;
        else if (endsWith(file, ".ply"))
            succeeded = binary != 0
                ? pcl::io::savePLYFileBinary(file, mesh->mesh) == 0
                : pcl::io::savePLYFile(file, mesh->mesh) == 0;
        else if (endsWith(file, ".stl"))
            succeeded = saveStl(file, mesh->mesh, binary != 0);
        return succeeded ? 0 : pcl_csharp::algorithm_failed;
    }
    catch (...)
    {
        return pcl_csharp::algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall meshVertexCount(void* handle)
{
    auto* mesh = static_cast<MeshHandle*>(handle);
    if (!mesh)
        return -1;

    try
    {
        pcl::PointCloud<pcl::PointXYZ> vertices;
        pcl::fromPCLPointCloud2(mesh->mesh.cloud, vertices);
        return static_cast<int>(vertices.size());
    }
    catch (...)
    {
        return -1;
    }
}

PCL_CSHARP_EXPORT int __stdcall meshCopyVertices(void* handle, float* xyz, int capacity)
{
    auto* mesh = static_cast<MeshHandle*>(handle);
    if (!mesh || !xyz || capacity < 0)
        return pcl_csharp::invalid_argument;

    try
    {
        pcl::PointCloud<pcl::PointXYZ> vertices;
        pcl::fromPCLPointCloud2(mesh->mesh.cloud, vertices);
        const int copyCount = static_cast<int>(vertices.size()) < capacity ? static_cast<int>(vertices.size()) : capacity;
        for (int i = 0; i < copyCount; ++i)
        {
            xyz[i * 3] = vertices[static_cast<std::size_t>(i)].x;
            xyz[i * 3 + 1] = vertices[static_cast<std::size_t>(i)].y;
            xyz[i * 3 + 2] = vertices[static_cast<std::size_t>(i)].z;
        }
        return copyCount;
    }
    catch (...)
    {
        return pcl_csharp::algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall meshCopyVerticesToCloud(void* handle, pcl::PointCloud<pcl::PointXYZ>* output)
{
    auto* mesh = static_cast<MeshHandle*>(handle);
    if (!mesh || !output)
        return pcl_csharp::invalid_argument;

    try
    {
        pcl::PointCloud<pcl::PointXYZ> vertices;
        pcl::fromPCLPointCloud2(mesh->mesh.cloud, vertices);
        *output = std::move(vertices);
        return 0;
    }
    catch (...)
    {
        return pcl_csharp::algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall meshPolygonCount(void* handle)
{
    auto* mesh = static_cast<MeshHandle*>(handle);
    return mesh ? static_cast<int>(mesh->mesh.polygons.size()) : -1;
}

PCL_CSHARP_EXPORT int __stdcall meshPolygonSize(void* handle, int index)
{
    auto* mesh = static_cast<MeshHandle*>(handle);
    if (!mesh || index < 0 || static_cast<std::size_t>(index) >= mesh->mesh.polygons.size())
        return -1;
    return static_cast<int>(mesh->mesh.polygons[static_cast<std::size_t>(index)].vertices.size());
}

PCL_CSHARP_EXPORT int __stdcall meshCopyPolygon(void* handle, int index, int* indices, int capacity)
{
    auto* mesh = static_cast<MeshHandle*>(handle);
    if (!mesh || !indices || capacity < 0 || index < 0 ||
        static_cast<std::size_t>(index) >= mesh->mesh.polygons.size())
        return pcl_csharp::invalid_argument;

    const auto& polygon = mesh->mesh.polygons[static_cast<std::size_t>(index)];
    const int copyCount = static_cast<int>(polygon.vertices.size()) < capacity
        ? static_cast<int>(polygon.vertices.size()) : capacity;
    for (int i = 0; i < copyCount; ++i)
        indices[i] = static_cast<int>(polygon.vertices[static_cast<std::size_t>(i)]);
    return copyCount;
}

PCL_CSHARP_EXPORT int __stdcall meshSetVertices(void* handle, const pcl::PointCloud<pcl::PointXYZ>* vertices)
{
    auto* mesh = static_cast<MeshHandle*>(handle);
    if (!mesh || !vertices)
        return pcl_csharp::invalid_argument;

    try
    {
        pcl::toPCLPointCloud2(*vertices, mesh->mesh.cloud);
        return 0;
    }
    catch (...)
    {
        return pcl_csharp::algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall meshAddPolygon(void* handle, const int* indices, int count)
{
    auto* mesh = static_cast<MeshHandle*>(handle);
    if (!mesh || count < 0 || (count > 0 && !indices))
        return pcl_csharp::invalid_argument;

    try
    {
        pcl::Vertices polygon;
        polygon.vertices.reserve(static_cast<std::size_t>(count));
        for (int i = 0; i < count; ++i)
        {
            if (indices[i] < 0)
                return pcl_csharp::invalid_argument;
            polygon.vertices.push_back(static_cast<std::uint32_t>(indices[i]));
        }
        mesh->mesh.polygons.push_back(std::move(polygon));
        return 0;
    }
    catch (...)
    {
        return pcl_csharp::algorithm_failed;
    }
}

PCL_CSHARP_EXPORT int __stdcall meshClearPolygons(void* handle)
{
    auto* mesh = static_cast<MeshHandle*>(handle);
    if (!mesh)
        return pcl_csharp::invalid_argument;
    mesh->mesh.polygons.clear();
    return 0;
}

PCL_CSHARP_EXPORT void* __stdcall meshGreedyProjection(
    const pcl::PointCloud<pcl::PointXYZ>* input,
    const pcl::PointCloud<pcl::Normal>* normals,
    double searchRadius, double mu, int maxNeighbors,
    double maxSurfaceAngle, double minAngle, double maxAngle,
    int normalConsistency)
{
    if (!input || !normals || input->empty() || input->size() != normals->size() ||
        !(searchRadius > 0.0) || !(mu > 0.0) || maxNeighbors <= 0 ||
        !(maxSurfaceAngle > 0.0) || !(minAngle >= 0.0) || !(maxAngle > minAngle) ||
        maxAngle > 3.14159265358979323846)
        return nullptr;

    try
    {
        pcl::PointCloud<pcl::PointNormal>::Ptr cloud(new pcl::PointCloud<pcl::PointNormal>);
        cloud->reserve(input->size());
        for (std::size_t i = 0; i < input->size(); ++i)
        {
            pcl::PointNormal point;
            point.x = input->points[i].x;
            point.y = input->points[i].y;
            point.z = input->points[i].z;
            point.normal_x = normals->points[i].normal_x;
            point.normal_y = normals->points[i].normal_y;
            point.normal_z = normals->points[i].normal_z;
            point.curvature = normals->points[i].curvature;
            cloud->push_back(point);
        }

        auto* handle = new MeshHandle;
        pcl::GreedyProjectionTriangulation<pcl::PointNormal> gp3;
        gp3.setInputCloud(cloud);
        gp3.setSearchRadius(static_cast<float>(searchRadius));
        gp3.setMu(static_cast<float>(mu));
        gp3.setMaximumNearestNeighbors(maxNeighbors);
        gp3.setMaximumSurfaceAngle(static_cast<float>(maxSurfaceAngle));
        gp3.setMinimumAngle(static_cast<float>(minAngle));
        gp3.setMaximumAngle(static_cast<float>(maxAngle));
        gp3.setNormalConsistency(normalConsistency != 0);
        gp3.reconstruct(handle->mesh);
        return handle;
    }
    catch (...)
    {
        return nullptr;
    }
}
