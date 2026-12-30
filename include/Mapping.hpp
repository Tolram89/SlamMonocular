/**
 * @file Mapping.hpp
 * @brief Declaration of the sparse monocular SLAM mapping module.
 */

#pragma once
#include "DoubleFrameData.hpp"
#include <unordered_set>

 /**
  * @class Mapping
  * @brief Initializes, extends and prunes a sparse 3D landmark map.
  *
  * Triangulates matched 2D observations using calibrated camera poses and rejects
  * geometrically unreliable points. Each accepted landmark stores a world-space
  * position, an ORB descriptor, an RGB color and observation statistics.
  *
  * @note Poses follow the camera-to-world convention (T_wc). In monocular
  * SLAM, the reconstructed translations and depths are expressed in arbitrary
  * map units, not necessarily meters. Keypoint coordinates must be consistent
  * with the camera intrinsics and corrected for lens distortion.
  *
  * @invariant map3D, descriptors3D, colors3D and stats share the same ordering:
  * landmark i corresponds to descriptor row i, color i and statistics i.
  */
class Mapping {
private:
	static constexpr double kMinParallaxDeg = 3.0; ///< Minimum individual triangulation angle, in degrees (strictly exceeded).
	static constexpr double kMinMedianParallaxDeg = 3.8; ///< Minimum median angle of accepted landmarks during initialization, in degrees.
	static constexpr double kMinDepthSpread = 1.2; ///< Minimum ratio between the 90th and 10th percentile depth samples at initialization.
	static constexpr double kMaxReprojectionError = 2.0; ///< Maximum reprojection error per observation, in pixels.
	cv::Mat descriptors3D; ///< One ORB descriptor row for each landmark, in map order.
	std::size_t kMinInitialPoints = 50; ///< Minimum number of accepted landmarks required to initialize the map.

	std::vector<cv::Point3f> map3D; ///< Triangulated landmark positions in world coordinates.

	double kMaxKnownDistance = 50.0; ///< Maximum Hamming distance for considering a descriptor already mapped.

	/**
	 * @brief Observation counters used to assess a landmark during probation.
	 */
	struct PointStats {
		int visible = 0; ///< Number of culling calls in which the landmark projects inside the image.
		int found = 0;   ///< Number of reported successful 3D-2D inlier observations.
	};
	std::vector<PointStats> stats; ///< Per-landmark observation statistics, in map order.
	static constexpr int kProbationViews = 10; ///< Minimum visible observations before a landmark can be culled.
	static constexpr int kMinFound = 3; ///< Minimum number of successful observations required to survive probation.

	std::vector<cv::Vec3b> colors3D; ///< RGB colors (8 bits per channel), in map order.

	/**
	 * @brief Triangulates matched keypoints and appends geometrically valid landmarks.
	 *
	 * Uses both camera projection matrices and converts homogeneous triangulated
	 * coordinates to world-space points. A point is accepted only if its
	 * triangulation angle exceeds kMinParallaxDeg and its depth and reprojection
	 * error are valid in both cameras.
	 *
	 * The descriptor and color are sampled from the current frame. BGR pixels
	 * are converted to RGB; other image types use a white color.
	 *
	 * @param[in] pair Reference/current frame pair with calibrated cameras,
	 * camera-to-world poses and valid 2D-2D feature matches.
	 * @param[in,out] points Accepted world-space 3D points.
	 * @param[in,out] descriptors Accepted ORB descriptor rows.
	 * @param[in,out] colors Accepted RGB colors.
	 * @param[in,out] parallaxs Accepted triangulation angles, in degrees.
	 * @pre The output containers must be aligned if they already contain data.
	 * @post All four outputs receive the same number of entries, in matching order.
	 */
	void triangulate(const DoubleFrameData& pair,
		std::vector<cv::Point3f>& points, cv::Mat& descriptors,
		std::vector<cv::Vec3b>& colors,
		std::vector<double>& parallaxs);

	/**
	 * @brief Checks whether the initial reconstruction has sufficient depth variation.
	 *
	 * Transforms the world points into the reference camera coordinate system,
	 * sorts their depths and compares the samples at indices n/10 and 9*n/10.
	 *
	 * @param points Accepted 3D points in world coordinates.
	 * @param reference Reference frame defining the camera coordinate system.
	 * @return @c true if the points are nonempty and the upper depth sample
	 * is at least kMinDepthSpread times the lower sample; @c false otherwise.
	 */
	bool hasEnoughDepthSpread(const std::vector<cv::Point3f>& points,
		const FrameData& reference) const;

	/**
	 * @brief Checks whether a descriptor is sufficiently similar to a mapped descriptor.
	 * @param descriptor One binary feature descriptor row.
	 * @return @c true if any stored descriptor has a Hamming distance less than
	 * or equal to kMaxKnownDistance; @c false otherwise.
	 * @note This is a descriptor-based duplicate heuristic, not a geometric
	 * verification that two observations correspond to the same physical point.
	 */
	bool isAlreadyMapped(const cv::Mat& descriptor) const;

	/**
	 * @brief Computes the camera projection matrix from its intrinsics and global pose.
	 *
	 * The projection maps homogeneous world coordinates to homogeneous pixels:
	 * P = K [I | 0] T_cw, where T_cw is the inverse of T_wc.
	 *
	 * @param frame Calibrated frame with a valid 4x4 camera-to-world pose.
	 * @return 3x4 world-to-image projection matrix.
	 */
	cv::Matx34d computeProjection(const FrameData& frame);

	/**
	 * @brief Extracts the camera center in world coordinates from its global pose.
	 * @param frame Frame containing the camera-to-world transformation.
	 * @return Camera center (the translation column of T_wc).
	 */
	cv::Point3d cameraCenter(const FrameData& frame);

	/**
	 * @brief Computes the triangulation angle subtended by a landmark at two camera centers.
	 *
	 * The angle is measured between the rays from each camera center to the
	 * same world point. A small angle makes depth estimation poorly conditioned.
	 *
	 * @param point Landmark position in world coordinates.
	 * @param center1 First camera center in world coordinates.
	 * @param center2 Second camera center in world coordinates.
	 * @return Angle in degrees, in the range [0, 180], or zero for degenerate rays.
	 */
	double computeParallax(const cv::Point3d& point,
		const cv::Point3d& center1, const cv::Point3d& center2);

	/**
	 * @brief Validates the depth and reprojection error of a 3D point in one camera.
	 *
	 * Rejects points with a camera-space depth less than or equal to 0.01 or
	 * greater than 2.0 map units. Divides the projected coordinates by depth
	 * and compares the resulting pixel with the measured observation.
	 *
	 * @param point Landmark in world coordinates.
	 * @param projection World-to-image projection matrix.
	 * @param pixel Observed keypoint in pixel coordinates.
	 * @return @c true if depth is valid and Euclidean reprojection error is
	 * less than or equal to kMaxReprojectionError; @c false otherwise.
	 */
	bool isReprojectionValid(const cv::Point3d& point,
		const cv::Matx34d& projection, const cv::Point2d& pixel);

public:
	/**
	 * @brief Constructs an empty, uninitialized sparse map.
	 */
	Mapping();

	/**
	 * @brief Extends an initialized map with new landmarks from a pair of frames.
	 *
	 * Excludes matches whose current-frame keypoint is already tracked, then
	 * triangulates the remaining matches. Rejects points whose descriptors are
	 * too similar to existing landmarks. New landmarks enter probation with
	 * zero observation counters.
	 *
	 * @param[in] pair Frame pair with calibrated camera poses and valid feature matches.
	 * @param[in] alreadyTrackedIndices Indices of already tracked keypoints in the
	 * current frame (DMatch::trainIdx), not indices in the 3D map.
	 * @return Number of new landmarks appended; zero if the map is uninitialized
	 * or no candidate is accepted.
	 * @note Expansion applies the per-point geometric tests, not the global
	 * median parallax and depth-spread checks used during initialization.
	 */
	int expand(const DoubleFrameData& pair, const std::unordered_set<int>& alreadyTrackedIndices = {});

	/**
	 * @brief Attempts to initialize an empty map by two-view triangulation.
	 *
	 * Requires at least kMinInitialPoints valid landmarks, sufficient depth
	 * spread in the reference camera, and a median triangulation angle at
	 * least kMinMedianParallaxDeg. The initial landmarks are marked as having
	 * passed probation by setting their counters to kProbationViews and kMinFound.
	 *
	 * @param[in] doubleFrameData Frame pair containing calibrated cameras,
	 * consistent camera-to-world poses and valid feature correspondences.
	 * @return @c true if the map was initialized; @c false if a map already
	 * exists or any initialization criterion is not met.
	 * @post A failed attempt leaves the existing map unchanged.
	 */
	bool initialized(DoubleFrameData& doubleFrameData);

	/**
	 * @brief Reports whether the map contains any landmarks.
	 * @return @c true if the map is nonempty; @c false otherwise.
	 */
	bool isInitialized() const;

	/**
	 * @brief Removes landmarks that have not been found often enough during probation.
	 *
	 * Increments the found counter of each reported inlier. Increments the
	 * visible counter of each landmark that projects in front of the current
	 * camera and inside the image bounds. Removes landmarks whose visible
	 * counter reaches kProbationViews while found is below kMinFound.
	 * Surviving landmark positions, descriptors, colors and statistics are
	 * compacted together.
	 *
	 * @param[in] frame Current frame with an estimated global pose and calibrated intrinsics.
	 * @param[in] inlierMapIndices Indices of the 3D landmarks used as inliers in
	 * the current pose estimate, in the map ordering before this call.
	 * @pre Inlier indices must be valid, unique map indices. Call only with a
	 * reliable current pose and inliers associated with that pose.
	 * @return Number of removed landmarks.
	 * @warning Removal can change landmark indices. Previously stored map
	 * indices must not be reused to identify landmarks after culling.
	 * @note Under the current counters-based policy, initial landmarks and
	 * landmarks that have reached kMinFound are no longer removed by probation.
	 */
	int cull(const FrameData& frame, const std::vector<int>& inlierMapIndices);

	/**
	 * @brief Returns the sparse landmark positions.
	 * @return Read-only reference to the world-space 3D points, in map order.
	 */
	const std::vector<cv::Point3f>& getMap() const;

	/**
	 * @brief Returns the binary descriptors associated with the map.
	 * @return Read-only reference to the descriptor matrix, one row per landmark.
	 * @note Do not retain row views or landmark indices across map modifications.
	 */
	const cv::Mat& getDescriptors() const;

	/**
	 * @brief Returns the colors associated with the map.
	 * @return Read-only reference to the RGB colors, one per landmark in map order.
	 */
	const std::vector<cv::Vec3b>& getColors() const;
};
