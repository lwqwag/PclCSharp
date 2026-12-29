add_executable(pcl_native_tests cloud_tests.cpp)
target_link_libraries(pcl_native_tests PRIVATE PclDll PointCloudDll pcl_common)
target_compile_definitions(pcl_native_tests PRIVATE NOMINMAX)
set_target_properties(pcl_native_tests PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
)

foreach(test_case IN ITEMS
    normal_consensus octree_change octree_compression round_models subset_search pcd_fields_filters smoothing_normals
    shot_matching hypotheses prerejective_registration icp_single_iteration icp_non_linear incremental_registration parallel_features
    filters extract_indices plane_projection features iss consensus ground smoothing hulls icp gicp ndt transform concatenate search_index pcd_fields_write conditional_removal feature_variants uniform_sampling grouping range_image range_image_pose point_with_range narf ism version mesh_reconstruction bspline typed_filters typed_point_clouds invalid_input
)
    add_test(NAME native.${test_case} COMMAND pcl_native_tests ${test_case})
    set_tests_properties(native.${test_case} PROPERTIES
        WORKING_DIRECTORY "$<TARGET_FILE_DIR:PclDll>"
        LABELS native
    )
endforeach()
