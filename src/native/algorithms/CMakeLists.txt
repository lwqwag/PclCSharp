cmake_minimum_required(VERSION 3.20)
project(PclDll CXX)

find_package(PCL REQUIRED)
find_package(VTK REQUIRED COMPONENTS CommonCore CommonDataModel IOGeometry)

# PCL 1.15.1 skips finite model normals and initializes only part of
# the occlusion depth buffer. Match each faulty expression exactly,
# leaving installed headers and already corrected PCL versions untouched.
find_path(PCL_HV_INCLUDE pcl/recognition/impl/hv/hv_go.hpp PATHS ${PCL_INCLUDE_DIRS} NO_DEFAULT_PATH REQUIRED)
function(pclcsharp_fix_hv name original corrected)
    set(header "${PCL_HV_INCLUDE}/pcl/recognition/impl/hv/${name}.hpp")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${header}")
    file(READ "${header}" source)
    string(FIND "${source}" "${original}" position)
    if(NOT position EQUAL -1)
        string(REPLACE "${original}" "${corrected}" source "${source}")
        file(CONFIGURE OUTPUT "${name}_corrected.hpp" CONTENT "@source@" @ONLY)
        string(TOUPPER "${name}" flag)
        set_property(SOURCE cloud_hypotheses.cpp APPEND PROPERTY COMPILE_DEFINITIONS "PCLCSHARP_FIX_${flag}")
    endif()
endfunction()
set_source_files_properties(cloud_hypotheses.cpp PROPERTIES INCLUDE_DIRECTORIES "${CMAKE_CURRENT_BINARY_DIR}")
pclcsharp_fix_hv(hv_go "if (isNormalFinite((*recog_model->normals_)[i]))"
    "if (!isNormalFinite((*recog_model->normals_)[i]))")
pclcsharp_fix_hv(occlusion_reasoning "std::fill_n(depth_, cx * cy,"
    "std::fill_n(depth_, cx_ * cy_,")

# Source files for the native algorithms DLL
set(SOURCES
    cloud_features.cpp
    cloud_mesh.cpp
    cloud_bspline.cpp
    cloud_pcd_fields.cpp
    cloud_conditions.cpp
    cloud_compression.cpp
    cloud_keypoints.cpp
    cloud_ism.cpp
    cloud_range_image.cpp
    cloud_recognition.cpp
    cloud_hypotheses.cpp
    cloud_filters.cpp
    cloud_registration.cpp
    cloud_search_index.cpp
    cloud_segmentation.cpp
    cloud_surface.cpp
    cloud_typed_filters.cpp
    cloud_version.cpp
    cloud_transform.cpp
    consensus_models.cpp
    filter.cpp
    io.cpp
    kdtree.cpp
    octree.cpp
    pcl_util.cpp
    sampleConsensus.cpp
    segmentation.cpp
    util_module.cpp
)

set(HEADERS
    cloud_algorithms.h
    include/pcl_csharp/cloud_api.h
    filter.h
    io.h
    kdtree.h
    octree.h
    pcl_util.h
    sampleConsensus.h
    segmentation.h
    util_module.h
)

add_library(PclDll SHARED ${SOURCES} ${HEADERS})
set_target_properties(PclDll PROPERTIES OUTPUT_NAME "PclCSharp.Native.Algorithms")

target_compile_options(PclDll PRIVATE ${PCL_DEFINITIONS})

target_compile_definitions(PclDll PRIVATE
    PCLSHARPWRAPPER_EXPORTS
    _WINDOWS
    _USRDLL
    FLANN_STATIC
    _USE_MATH_DEFINES
    NOMINMAX
)

target_include_directories(PclDll PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include" PRIVATE ${PCL_INCLUDE_DIRS})
if (PCLCSHARP_ENABLE_VISUALIZATION)
    target_compile_definitions(PclDll PRIVATE PCLCSHARP_HAS_VISUALIZATION)
    find_package(VTK REQUIRED COMPONENTS RenderingContextOpenGL2)
    target_sources(PclDll PRIVATE cloud_visualization.cpp)
    target_link_libraries(PclDll PRIVATE VTK::RenderingContextOpenGL2)
    if (WIN32)
        find_package(VTK REQUIRED COMPONENTS RenderingOpenGL2 RenderingUI InteractionStyle IOLegacy IOXML)
        target_sources(PclDll PRIVATE vtk_view.cpp)
        target_link_libraries(PclDll PRIVATE VTK::RenderingOpenGL2 VTK::RenderingUI
            VTK::InteractionStyle VTK::IOLegacy VTK::IOXML)
    endif()
endif()

target_link_libraries(PclDll PRIVATE ${PCL_LIBRARIES} VTK::CommonCore VTK::CommonDataModel VTK::IOGeometry)
target_link_directories(PclDll PRIVATE ${PCL_LIBRARY_DIRS})

if(MSVC)
    target_compile_options(PclDll PRIVATE /W3 /MP)
    # Suppress noisy warnings common in PCL headers
    target_compile_options(PclDll PRIVATE /wd4996 /wd4251 /wd4275)
endif()
