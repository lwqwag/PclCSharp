#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#ifdef PCLSHARPWRAPPER_EXPORTS
#define PCL_CSHARP_EXPORT extern "C" __declspec(dllexport)
#else
#define PCL_CSHARP_EXPORT extern "C" __declspec(dllimport)
#endif

namespace pcl_csharp
{
    using Cloud = pcl::PointCloud<pcl::PointXYZ>;
    struct HullFaces;
    struct IncrementalRegistrationState;

    constexpr int invalid_argument = -1;
    constexpr int algorithm_failed = -2;
}

PCL_CSHARP_EXPORT int __stdcall cloudRemoveNonFinite(const pcl_csharp::Cloud* input, pcl_csharp::Cloud* output);
PCL_CSHARP_EXPORT int __stdcall cloudCropBox(const pcl_csharp::Cloud* input, pcl_csharp::Cloud* output,
    float min_x, float min_y, float min_z, float max_x, float max_y, float max_z, int negative);
PCL_CSHARP_EXPORT int __stdcall cloudRandomSample(
    const pcl_csharp::Cloud* input, pcl_csharp::Cloud* output, unsigned int count, unsigned int seed);
PCL_CSHARP_EXPORT int __stdcall cloudExtractIndices(
    const pcl_csharp::Cloud* input, pcl_csharp::Cloud* output, const int* indices, int count, int negative);
PCL_CSHARP_EXPORT int __stdcall cloudExtractNormalIndices(
    const pcl::PointCloud<pcl::Normal>* input, pcl::PointCloud<pcl::Normal>* output,
    const int* indices, int count, int negative);
PCL_CSHARP_EXPORT int __stdcall cloudProjectOnPlane(
    const pcl_csharp::Cloud* input, pcl_csharp::Cloud* output, float a, float b, float c, float d);

PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormals(const pcl_csharp::Cloud* input, double radius, float* output, int count);
PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormalsKSearch(
    const pcl_csharp::Cloud* input, int k, pcl::PointCloud<pcl::Normal>* output);
PCL_CSHARP_EXPORT int __stdcall cloudEstimateFpfh(
    const pcl_csharp::Cloud* input, double normal_radius, double feature_radius, float* output, int count);

PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormalsIndices(
    const pcl_csharp::Cloud* input, double radius, const int* indices, int index_count,
    float* output, int output_count);
PCL_CSHARP_EXPORT int __stdcall cloudComputePfh(
    const pcl_csharp::Cloud* input, const void* normals, double radius, float* output, int count);
PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormalsIntegral(
    const pcl_csharp::Cloud* input, double max_depth_change_factor, double normal_smoothing_size,
    int depth_dependent, float* output, int count);
PCL_CSHARP_EXPORT int __stdcall hough3DGrouping(
    const pcl_csharp::Cloud* model, const void* model_normals,
    const pcl_csharp::Cloud* scene, const void* scene_normals,
    const int* query, const int* match, const float* distances, int correspondence_count,
    double rf_radius, double hough_threshold,
    int* cluster_offsets, int offset_capacity,
    int* cluster_query, int* cluster_match, float* cluster_distances, int correspondence_capacity,
    float* transforms, int transform_capacity);
PCL_CSHARP_EXPORT int __stdcall cloudComputeKeypointFeatures(
    const pcl_csharp::Cloud* input, const void* normals, double radius, const int* indices, int count,
    float* frames, float* descriptors);
// A thread count of 1, or a build without OpenMP feature support, uses the serial estimator.
PCL_CSHARP_EXPORT int __stdcall cloudFeaturesOpenMpAvailable();
PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormalsWithThreads(const pcl_csharp::Cloud* input, double radius,
    float* output, int count, int thread_count);
PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormalsKSearchWithThreads(const pcl_csharp::Cloud* input, int k,
    pcl::PointCloud<pcl::Normal>* output, int thread_count);
PCL_CSHARP_EXPORT int __stdcall cloudEstimateNormalsIndicesWithThreads(const pcl_csharp::Cloud* input, double radius,
    const int* indices, int index_count, float* output, int output_count, int thread_count);
PCL_CSHARP_EXPORT int __stdcall cloudEstimateFpfhWithThreads(const pcl_csharp::Cloud* input, double normal_radius,
    double feature_radius, float* output, int count, int thread_count);
PCL_CSHARP_EXPORT int __stdcall cloudComputeKeypointFeaturesWithThreads(const pcl_csharp::Cloud* input,
    const void* normals, double radius, const int* indices, int count, float* frames, float* descriptors,
    int thread_count);
PCL_CSHARP_EXPORT int __stdcall cloudMatchShot352(
    const float* model, int model_count, const float* scene, int scene_count, double max_squared_distance,
    int* model_rows, int* scene_rows, float* distances);
PCL_CSHARP_EXPORT int __stdcall hough3DGroupingWithFrames(
    const pcl_csharp::Cloud* model, const float* model_frames,
    const pcl_csharp::Cloud* scene, const float* scene_frames,
    const int* query, const int* match, const float* distances, int correspondence_count,
    double bin_size, double hough_threshold,
    int* cluster_offsets, int offset_capacity,
    int* cluster_query, int* cluster_match, float* cluster_distances, int correspondence_capacity,
    float* transforms, int transform_capacity);
PCL_CSHARP_EXPORT int __stdcall cloudVerifyHypotheses(
    const pcl_csharp::Cloud* scene, const pcl_csharp::Cloud* const* aligned, int count,
    float resolution, float inlier, float normal_radius, float occlusion_threshold, int occlusion,
    float regularizer, float clutter_radius, float clutter_regularizer, int detect_clutter,
    float occupancy_resolution, unsigned char* mask);

PCL_CSHARP_EXPORT int __stdcall geometricConsistencyGrouping(
    const pcl_csharp::Cloud* model, const pcl_csharp::Cloud* scene,
    const int* query, const int* match, const float* distances, int correspondence_count,
    double gc_size, int gc_threshold,
    int* cluster_offsets, int offset_capacity,
    int* cluster_query, int* cluster_match, float* cluster_distances, int correspondence_capacity,
    float* transforms, int transform_capacity);

PCL_CSHARP_EXPORT void* __stdcall rangeImageCreate(
    const pcl_csharp::Cloud* input, double angular_resolution,
    double max_angle_width, double max_angle_height);
PCL_CSHARP_EXPORT void* __stdcall rangeImageCreateFromPose(
    const pcl_csharp::Cloud* input, const float* sensor_pose, double angular_resolution,
    double max_angle_width, double max_angle_height);
PCL_CSHARP_EXPORT void __stdcall rangeImageDestroy(void* range_image);
PCL_CSHARP_EXPORT int __stdcall rangeImageWidth(void* range_image);
PCL_CSHARP_EXPORT int __stdcall rangeImageHeight(void* range_image);
PCL_CSHARP_EXPORT float __stdcall rangeImageAngularResolution(void* range_image);
PCL_CSHARP_EXPORT int __stdcall rangeImageCopyRanges(
    void* range_image, float* output, int capacity);
PCL_CSHARP_EXPORT int __stdcall rangeImageBorderDescriptionsEx(
    void* range_image, int* values, int capacity);

PCL_CSHARP_EXPORT int __stdcall rangeImageBorderDescriptions(
    void* range_image, int* xy, int capacity);
PCL_CSHARP_EXPORT int __stdcall narfKeypointIndices(
    void* range_image, double support_size, double min_interest, int max_points,
    int* indices, int capacity);
PCL_CSHARP_EXPORT int __stdcall narfDescriptors(
    void* range_image, const int* indices, int count, double support_size,
    int rotation_invariant, float* output, int capacity);

PCL_CSHARP_EXPORT int __stdcall rangeImageVisualizerShow(
    void* range_image, double min_value, double max_value, int grayscale, const char* title);

PCL_CSHARP_EXPORT int __stdcall rangeImageGetPoint(
    void* range_image, int x, int y, double* output);

PCL_CSHARP_EXPORT void* __stdcall ismTrainerCreate();
PCL_CSHARP_EXPORT void __stdcall ismTrainerDestroy(void* trainer);
PCL_CSHARP_EXPORT int __stdcall ismTrainerAdd(
    void* trainer, const pcl_csharp::Cloud* cloud, const void* normals, int class_id);
PCL_CSHARP_EXPORT int __stdcall ismTrainerSetParameters(
    void* trainer, double sampling_size, double feature_radius, int number_of_clusters);
PCL_CSHARP_EXPORT void* __stdcall ismTrainerTrain(void* trainer);
PCL_CSHARP_EXPORT void* __stdcall ismModelLoad(const char* path);
PCL_CSHARP_EXPORT int __stdcall ismModelSave(void* model, const char* path);
PCL_CSHARP_EXPORT void __stdcall ismModelDestroy(void* model);
PCL_CSHARP_EXPORT int __stdcall ismModelNumberOfClasses(void* model);
PCL_CSHARP_EXPORT int __stdcall ismModelNumberOfVisualWords(void* model);
PCL_CSHARP_EXPORT int __stdcall ismModelNumberOfClusters(void* model);
PCL_CSHARP_EXPORT int __stdcall ismModelDescriptorDimension(void* model);
PCL_CSHARP_EXPORT void* __stdcall ismClassify(
    void* model, const pcl_csharp::Cloud* cloud, const void* normals,
    int class_of_interest, double feature_radius);
PCL_CSHARP_EXPORT void __stdcall ismVoteDestroy(void* votes);
PCL_CSHARP_EXPORT int __stdcall ismVoteCount(void* votes);
PCL_CSHARP_EXPORT int __stdcall ismVoteFindPeaks(
    void* votes, int class_id, double radius, double sigma, float* output, int capacity);
PCL_CSHARP_EXPORT double __stdcall ismVoteDensity(
    void* votes, double x, double y, double z, double sigma);

PCL_CSHARP_EXPORT int __stdcall cloudPclVersion(char* buffer, int capacity);
PCL_CSHARP_EXPORT int __stdcall cloudPclVersionMajor();
PCL_CSHARP_EXPORT int __stdcall cloudPclVersionMinor();
PCL_CSHARP_EXPORT int __stdcall cloudPclVersionRevision();
PCL_CSHARP_EXPORT int __stdcall cloudPclVersionNumber();

PCL_CSHARP_EXPORT int __stdcall cloudUniformSampling(
    const pcl_csharp::Cloud* input, double radius, pcl_csharp::Cloud* output);
PCL_CSHARP_EXPORT int __stdcall cloudUniformSamplingIndices(
    const pcl_csharp::Cloud* input, double radius, int* indices, int capacity);

PCL_CSHARP_EXPORT int __stdcall cloudComputeBoard(
    const pcl_csharp::Cloud* input, const void* normals, double radius, float* output, int count);
PCL_CSHARP_EXPORT int __stdcall cloudComputeShot352(
    const pcl_csharp::Cloud* input, const void* normals, double radius, float* output, int count);

PCL_CSHARP_EXPORT int __stdcall cloudDetectIssKeypoints(const pcl_csharp::Cloud* input, pcl_csharp::Cloud* output,
    double salient_radius, double non_max_radius, double threshold21, double threshold32, int min_neighbors);

PCL_CSHARP_EXPORT int __stdcall cloudAlignIcp(const pcl_csharp::Cloud* source, const pcl_csharp::Cloud* target,
    pcl_csharp::Cloud* output, int iterations, double max_distance, double transformation_epsilon,
    const float* initial_transform, float* transform, double* fitness);
// The matrix maps source to target. A return value of 0 leaves output unchanged and returns identity and infinity.
PCL_CSHARP_EXPORT int __stdcall cloudAlignIcpNonLinear(const pcl::PointCloud<pcl::PointNormal>* source,
    const pcl::PointCloud<pcl::PointNormal>* target, pcl::PointCloud<pcl::PointNormal>* output,
    int iterations, double max_distance, double transformation_epsilon, float curvature_weight,
    const float* initial_transform, float* transform, double* fitness);
PCL_CSHARP_EXPORT pcl_csharp::IncrementalRegistrationState* __stdcall cloudCreateIncrementalRegistration();
PCL_CSHARP_EXPORT void __stdcall cloudDeleteIncrementalRegistration(pcl_csharp::IncrementalRegistrationState* state);
// The guess maps the new frame to the last accepted frame. The returned matrix maps to the first frame.
// A return value of 0 leaves output, target frame and cumulative pose unchanged and returns that pose and infinity.
PCL_CSHARP_EXPORT int __stdcall cloudRegisterIncrementalFrame(pcl_csharp::IncrementalRegistrationState* state,
    const pcl::PointCloud<pcl::PointNormal>* frame, pcl::PointCloud<pcl::PointNormal>* output,
    int iterations, double max_distance, double transformation_epsilon, float curvature_weight,
    const float* initial_transform, float* transform_to_first, double* fitness);
PCL_CSHARP_EXPORT int __stdcall cloudAlignGicp(const pcl_csharp::Cloud* source, const pcl_csharp::Cloud* target,
    pcl_csharp::Cloud* output, int iterations, double max_distance, double transformation_epsilon,
    int correspondence_neighbors, const float* initial_transform, float* transform, double* fitness);
PCL_CSHARP_EXPORT int __stdcall cloudAlignNdt(const pcl_csharp::Cloud* source, const pcl_csharp::Cloud* target,
    pcl_csharp::Cloud* output, int iterations, float resolution, double step_size, double transformation_epsilon,
    const float* initial_transform, float* transform, double* fitness);
// Returns 1 on convergence. On return value 0, output is untouched, transform is identity and fitness is infinity.
PCL_CSHARP_EXPORT int __stdcall cloudAlignPrerejective(const pcl_csharp::Cloud* source,
    const pcl_csharp::Cloud* target, pcl_csharp::Cloud* output, double normal_radius, double feature_radius,
    double max_distance, int iterations, int number_of_samples, int correspondence_randomness,
    float similarity_threshold, float inlier_fraction, float* transform, double* fitness);

PCL_CSHARP_EXPORT int __stdcall cloudFitConsensusModel(const pcl_csharp::Cloud* input, int model,
    double distance_threshold, int max_iterations, float* coefficients, int coefficient_count,
    int* output_indices, int index_capacity);
PCL_CSHARP_EXPORT int __stdcall cloudFitConsensusModelWithLimits(const pcl_csharp::Cloud* input, int model,
    double distance_threshold, int max_iterations, double min_radius, double max_radius, int optimize,
    float* coefficients, int coefficient_count, int* output_indices, int index_capacity);
PCL_CSHARP_EXPORT int __stdcall cloudFitModelFromNormals(
    const pcl_csharp::Cloud* input, const pcl::PointCloud<pcl::Normal>* normals, int model,
    double distance_threshold, int max_iterations, double normal_weight,
    double lower_limit, double upper_limit, int optimize,
    float* coefficients, int coefficient_count, int* output_indices, int index_capacity);
PCL_CSHARP_EXPORT int __stdcall cloudExtractGroundIndices(const pcl_csharp::Cloud* input, float cell_size,
    int max_window_size, float slope, float initial_distance, float max_distance, int* output_indices, int index_capacity);

PCL_CSHARP_EXPORT int __stdcall cloudReconstructHull(const pcl_csharp::Cloud* input, pcl_csharp::Cloud* output,
    int dimension, double alpha, pcl_csharp::HullFaces** faces);
PCL_CSHARP_EXPORT void __stdcall cloudFreeHullFaces(pcl_csharp::HullFaces* faces);
PCL_CSHARP_EXPORT int __stdcall cloudHullFaceSize(const pcl_csharp::HullFaces* faces, int index);
PCL_CSHARP_EXPORT int __stdcall cloudCopyHullFace(const pcl_csharp::HullFaces* faces, int index, int* output, int count);
PCL_CSHARP_EXPORT int __stdcall cloudMovingLeastSquares(
    const pcl_csharp::Cloud* input, pcl_csharp::Cloud* output, double radius, int polynomial_order);
PCL_CSHARP_EXPORT int __stdcall cloudMovingLeastSquaresWithNormals(
    const pcl_csharp::Cloud* input, pcl::PointCloud<pcl::PointNormal>* output, double radius, int polynomial_order);

PCL_CSHARP_EXPORT int __stdcall cloudTransform(
    const pcl_csharp::Cloud* input, pcl_csharp::Cloud* output, const float* transform);
PCL_CSHARP_EXPORT int __stdcall cloudConcatenate(
    const pcl_csharp::Cloud* first, const pcl_csharp::Cloud* second, pcl_csharp::Cloud* output);

/* Reusable KdTree index. Create once, query many times, destroy when done. */
PCL_CSHARP_EXPORT void* __stdcall kdTreeIndexCreateSubset(const pcl_csharp::Cloud* input, const int* subset, int count);
PCL_CSHARP_EXPORT void* __stdcall octreeIndexCreateSubset(const pcl_csharp::Cloud* input, float resolution, const int* subset, int count);
PCL_CSHARP_EXPORT void* __stdcall kdTreeIndexCreate(const pcl_csharp::Cloud* input);
PCL_CSHARP_EXPORT void __stdcall kdTreeIndexDestroy(void* index);
PCL_CSHARP_EXPORT int __stdcall kdTreeIndexNearestKSearch(
    void* index, float x, float y, float z, int k, int* out_indices, float* out_sqdist);
PCL_CSHARP_EXPORT int __stdcall kdTreeIndexRadiusSearch(
    void* index, float x, float y, float z, float radius, int max_nn, int* out_indices, float* out_sqdist);

/* Reusable octree index with KNN, radius and voxel queries. */
PCL_CSHARP_EXPORT void* __stdcall octreeIndexCreate(const pcl_csharp::Cloud* input, float resolution);
PCL_CSHARP_EXPORT void __stdcall octreeIndexDestroy(void* index);
PCL_CSHARP_EXPORT int __stdcall octreeIndexNearestKSearch(
    void* index, float x, float y, float z, int k, int* out_indices, float* out_sqdist);
PCL_CSHARP_EXPORT int __stdcall octreeIndexRadiusSearch(
    void* index, float x, float y, float z, float radius, int max_nn, int* out_indices, float* out_sqdist);
PCL_CSHARP_EXPORT int __stdcall octreeIndexVoxelSearch(
    void* index, float x, float y, float z, int* out_indices, int capacity);

/* Online octree codec. Encoded bytes are borrowed until the next encode/reset/destroy. */
PCL_CSHARP_EXPORT void* __stdcall octreeCodecCreate(int profile, int decoder);
PCL_CSHARP_EXPORT void __stdcall octreeCodecDestroy(void* codec);
PCL_CSHARP_EXPORT void __stdcall octreeCodecReset(void* codec);
PCL_CSHARP_EXPORT int __stdcall octreeCodecEncode(void* codec, const void* input, int rgba,
    const char** bytes, int* key_frame);
PCL_CSHARP_EXPORT int __stdcall octreeCodecDecode(void* codec, const char* bytes, int length,
    void* output, int rgba);

/* First frame establishes the baseline. Each subsequent update replaces it. */
PCL_CSHARP_EXPORT void* __stdcall octreeChangeCreate(double resolution);
PCL_CSHARP_EXPORT void __stdcall octreeChangeDestroy(void* detector);
PCL_CSHARP_EXPORT int __stdcall octreeChangeReset(void* detector);
PCL_CSHARP_EXPORT int __stdcall octreeChangeUpdate(void* detector, const pcl_csharp::Cloud* input,
    int min_points_per_voxel, int* out_indices, int capacity);

/* PCD field reader (lightweight PCLPointCloud2 view). */
PCL_CSHARP_EXPORT void* __stdcall pcdFieldsLoad(const char* path);
PCL_CSHARP_EXPORT void __stdcall pcdFieldsDestroy(void* handle);
PCL_CSHARP_EXPORT int __stdcall pcdFieldsExtractIndices(
    void* handle, const int* indices, int count, int negative, void** output);
PCL_CSHARP_EXPORT int __stdcall pcdFieldsVoxelDownSample(
    void* handle, double leaf_size, const int* preserve_fields, int preserve_count, void** output);
PCL_CSHARP_EXPORT int __stdcall pcdFieldsPointCount(void* handle);
PCL_CSHARP_EXPORT int __stdcall pcdFieldsFieldCount(void* handle);
PCL_CSHARP_EXPORT int __stdcall pcdFieldsFieldInfo(
    void* handle, int index, char* name, int name_capacity, int* offset, int* datatype, int* count);
PCL_CSHARP_EXPORT int __stdcall pcdFieldsCopyField(
    void* handle, const char* name, unsigned char* buffer, int buffer_size);
PCL_CSHARP_EXPORT int __stdcall pcdFieldsSave(void* handle, const char* path, int binary);
PCL_CSHARP_EXPORT int __stdcall pcdFieldsSetField(
    void* handle, const char* name, const unsigned char* data, int data_size, int datatype, int count);
PCL_CSHARP_EXPORT int __stdcall pcdFieldsRemoveField(void* handle, const char* name);

/* Field-preserving filters for XYZI, XYZRGB, XYZRGBA and PointNormal clouds. */
PCL_CSHARP_EXPORT int __stdcall typedFilterVoxel(
    void* input, void* output, int kind, double leaf_size);
PCL_CSHARP_EXPORT int __stdcall typedFilterStatistical(
    void* input, void* output, int kind, int mean_k, float stddev_multiplier, int negative);
PCL_CSHARP_EXPORT int __stdcall typedFilterRadius(
    void* input, void* output, int kind, double radius, int min_neighbors, int negative);
PCL_CSHARP_EXPORT int __stdcall typedFilterPassThrough(
    void* input, void* output, int kind, const char* field_name, double limit_min, double limit_max);
PCL_CSHARP_EXPORT int __stdcall typedFilterCropBox(
    void* input, void* output, int kind,
    double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int negative);

PCL_CSHARP_EXPORT int __stdcall typedFilterBilateral(
    void* input, void* output, int kind, double sigma_s, double sigma_r);

/* Conditional removal: FieldComparison + ConditionAnd/ConditionOr trees. */
PCL_CSHARP_EXPORT void* __stdcall conditionField(
    int kind, const char* field_name, int op, double value);
PCL_CSHARP_EXPORT void* __stdcall conditionAnd(int kind, void* left, void* right);
PCL_CSHARP_EXPORT void* __stdcall conditionOr(int kind, void* left, void* right);
PCL_CSHARP_EXPORT void __stdcall conditionDestroy(void* condition);
PCL_CSHARP_EXPORT int __stdcall conditionalRemoval(
    void* input, void* output, int kind, void* condition, int keep_organized);

/* Polygon mesh (PCL PolygonMesh) handling and OBJ/PLY/STL IO. */
PCL_CSHARP_EXPORT void* __stdcall meshCreate();
PCL_CSHARP_EXPORT void __stdcall meshDestroy(void* handle);
PCL_CSHARP_EXPORT int __stdcall meshLoad(void* handle, const char* path);
PCL_CSHARP_EXPORT int __stdcall meshSave(void* handle, const char* path, int binary);
PCL_CSHARP_EXPORT int __stdcall meshVertexCount(void* handle);
PCL_CSHARP_EXPORT int __stdcall meshCopyVertices(void* handle, float* xyz, int capacity);
PCL_CSHARP_EXPORT int __stdcall meshCopyVerticesToCloud(void* handle, pcl::PointCloud<pcl::PointXYZ>* output);
PCL_CSHARP_EXPORT void* __stdcall meshFitBSplineSurface(
    const pcl::PointCloud<pcl::PointXYZ>* input,
    int order, int refinement, int iterations, int mesh_resolution,
    double interior_smoothness, double interior_weight,
    double boundary_smoothness, double boundary_weight);
PCL_CSHARP_EXPORT void* __stdcall meshFitTrimmedBSplineSurface(
    const pcl::PointCloud<pcl::PointXYZ>* input,
    int order, int refinement, int iterations, int mesh_resolution,
    double interior_smoothness, double interior_weight,
    double boundary_smoothness, double boundary_weight);
PCL_CSHARP_EXPORT int __stdcall surfaceFitBSplineCurve2D(
    const pcl::PointCloud<pcl::PointXYZ>* input,
    int order, int control_points, int method, double smoothness, double r_scale,
    int samples, float* output, int capacity);

PCL_CSHARP_EXPORT void* __stdcall meshGreedyProjection(
    const pcl::PointCloud<pcl::PointXYZ>* input,
    const pcl::PointCloud<pcl::Normal>* normals,
    double search_radius, double mu, int max_neighbors,
    double max_surface_angle, double min_angle, double max_angle,
    int normal_consistency);

PCL_CSHARP_EXPORT int __stdcall meshPolygonCount(void* handle);
PCL_CSHARP_EXPORT int __stdcall meshPolygonSize(void* handle, int index);
PCL_CSHARP_EXPORT int __stdcall meshCopyPolygon(void* handle, int index, int* indices, int capacity);
PCL_CSHARP_EXPORT int __stdcall meshSetVertices(void* handle, const pcl::PointCloud<pcl::PointXYZ>* vertices);
PCL_CSHARP_EXPORT int __stdcall meshAddPolygon(void* handle, const int* indices, int count);
PCL_CSHARP_EXPORT int __stdcall meshClearPolygons(void* handle);
