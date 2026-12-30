/**
 * @file Tracking.hpp
 * @brief Declaration of the monocular SLAM camera tracking module.
 */

#pragma once
#include <opencv2/features2d.hpp>
#include <unordered_set>
#include "DoubleFrameData.hpp"

 /**
  * @class Tracking
  * @brief Estimates camera motion from two-view matches or an existing 3D map.
  *
  * During initialization, matches ORB descriptors, estimates the Essential
  * matrix and recovers relative camera motion. During ongoing tracking,
  * establishes 3D-2D correspondences by projection, with descriptor-only
  * matching as a fallback, and estimates the global pose using PnP RANSAC.
  *
  * @note A global pose is a 4x4 camera-to-world transformation (T_wc).
  * Two-view relative motion transforms reference-camera coordinates into
  * current-camera coordinates. The initial translation has an arbitrary
  * scale; subsequent PnP translations use the scale of the existing map.
  * Keypoint coordinates must be consistent with the calibrated intrinsics
  * and corrected for lens distortion.
  */
class Tracking {
private:
    cv::Ptr<cv::DescriptorMatcher> matcher; ///< Brute-force matcher using Hamming distance.
    int trackedCount = 0; ///< Number of inlier correspondences from the last successful map-based pose estimate.

    std::unordered_set<int> trackedKeypointIndices; ///< Current-frame keypoint indices of the last successful PnP inliers.

    std::vector<int> trackedMapIndices; ///< Landmark indices of the last successful PnP inliers, in the map ordering at that time.

    static constexpr float kSearchRadius = 30.0f; ///< Pixel radius of the projection-based feature search.
    static constexpr float kMaxHamming = 64.0f; ///< Maximum Hamming distance for projection-based descriptor matches.

    /**
     * @brief Matches existing landmarks to features near their predicted image positions.
     *
     * Projects the 3D map using the current pose estimate, rejects landmarks
     * behind the camera or outside the image, and searches nearby keypoints
     * using a spatial grid. Applies a Hamming-distance threshold and a
     * 0.8 ratio test, retaining only the best landmark for each current keypoint.
     *
     * @param frame Current frame with a predicted global pose, calibrated
     * intrinsics, keypoints and their descriptors.
     * @param map Landmark positions in world coordinates.
     * @param mapDescriptors Map descriptors in the same order as the landmarks.
     * @return 3D-2D matches with queryIdx indexing the map and trainIdx indexing
     * the current frame's keypoints and descriptors.
     * @pre The map and its descriptor rows must be aligned, and the frame must
     * contain one descriptor row per keypoint.
     */
    std::vector<cv::DMatch> matchByProjection(const FrameData& frame,
        const std::vector<cv::Point3f>& map, const cv::Mat& mapDescriptors) const;

    /**
     * @brief Estimates the global camera pose from 3D-2D correspondences.
     *
     * Requires at least 20 matches and 20 PnP RANSAC inliers. Uses 100 RANSAC
     * iterations, a 2-pixel reprojection error threshold and 0.99 confidence.
     * On success, converts the world-to-camera estimate into a camera-to-world
     * pose and records the inlier map and keypoint indices.
     *
     * @param[in,out] frame Current frame whose global pose is updated on success.
     * @param[in] map Landmark positions in world coordinates.
     * @param[in] matches Correspondences whose queryIdx indexes map and trainIdx
     * indexes frame.keypoints.
     * @return @c true if a pose with sufficient inliers was found; @c false otherwise.
     * @post On failure, the input pose and statistics from the last successful
     * PnP estimate are unchanged.
     */
    bool solvePose(FrameData& frame, const std::vector<cv::Point3f>& map,
        const std::vector<cv::DMatch>& matches);

    /**
     * @brief Estimates the relative pose between the matched reference and current frames.
     *
     * Requires at least 30 matches and sufficient median image displacement.
     * Estimates the Essential matrix using RANSAC, recovers rotation and
     * translation direction, and retains the correspondences accepted by
     * pose recovery. A successful estimate requires at least 30 inliers.
     *
     * @param[in,out] doubleFrameData Frame pair with correspondences and calibrated
     * intrinsics. Its matches may be filtered and its relativePose is set on success.
     * @return @c true if the relative pose was estimated successfully; @c false otherwise.
     * @note The recovered translation direction is scaled to a fixed norm of
     * 0.05 map units. This is the chosen monocular scale, not a metric distance.
     * The relative transformation maps reference-camera points to current-camera points.
     */
    bool estimateMotion(DoubleFrameData& doubleFrameData);

    /**
     * @brief Checks whether matched observations exhibit sufficient image motion.
     *
     * Computes the median Euclidean displacement between corresponding
     * keypoints. This is an image-space motion test, not a direct measurement
     * of the geometric triangulation angle.
     *
     * @param pointsPrevious Keypoint coordinates in the reference frame, in pixels.
     * @param pointsCurrent Corresponding keypoint coordinates in the current frame, in pixels.
     * @return @c true if the median displacement is strictly greater than 30 pixels;
     * @c false otherwise.
     * @pre The two vectors must contain corresponding points in the same order
     * and have equal sizes.
     */
    bool isMotionValid(const std::vector<cv::Point2f>& pointsPrevious,
        const std::vector<cv::Point2f>& pointsCurrent);

    /**
     * @brief Matches binary descriptors using a Hamming-distance ratio and reverse consistency test.
     *
     * Filters the forward nearest-neighbor matches using Lowe's ratio test
     * (0.70), then matches the candidate descriptors back to the query set
     * and retains only reverse-consistent matches passing the same test.
     *
     * @param query Query descriptor matrix (one descriptor per row).
     * @param train Train descriptor matrix (one descriptor per row).
     * @return Accepted matches whose queryIdx and trainIdx refer to the
     * respective input matrices; an empty vector if no match is accepted.
     */
    std::vector<cv::DMatch> matchDescriptors(const cv::Mat& query, const cv::Mat& train);

public:
    /**
     * @brief Constructs a Tracking instance with a Hamming-distance brute-force matcher.
     */
    Tracking();

    /**
     * @brief Establishes 2D-2D feature correspondences between a pair of frames.
     * @param[in,out] doubleFrameData Reference/current frame pair whose matches
     * are replaced with the accepted descriptor correspondences.
     * @note queryIdx refers to the reference frame and trainIdx to the current
     * frame. This method does not estimate a pose or validate epipolar geometry.
     */
    void matchFeatures(DoubleFrameData& doubleFrameData);

    /**
     * @brief Estimates the current global pose from a reference frame.
     *
     * Starts by copying the reference global pose into the current frame.
     * If the camera is calibrated and matching and relative motion estimation
     * succeed, composes the new pose as:
     * current.globalPose = previous.globalPose * inverse(relativePose).
     *
     * @param[in,out] doubleFrameData Frame pair containing the reference/current
     * observations and poses. Updates the matches and relativePose during
     * estimation, and the current frame's globalPose.
     * @return @c true if the pose estimation succeeds; @c false otherwise.
     * @post On failure, the current global pose remains equal to the reference
     * global pose. The matches may already have been replaced or filtered.
     * @note This method is intended for two-view initialization. It does not
     * update the inlier statistics returned by the map-based tracking getters.
     */
    bool estimatePose(DoubleFrameData& doubleFrameData);

    /**
     * @brief Estimates the current camera pose from an existing 3D map.
     *
     * Uses the input global pose as a prediction for projection-based feature
     * matching. If PnP fails with these correspondences, attempts descriptor
     * matching over the entire image and runs PnP again.
     *
     * @param[in,out] frame Current frame with a predicted global pose, calibrated
     * intrinsics and corresponding keypoints/descriptors.
     * @param[in] map World-space 3D landmarks.
     * @param[in] mapDescriptors Binary descriptors, one row per map landmark
     * in the same order.
     * @return @c true if PnP estimates a pose with sufficient inliers;
     * @c false otherwise.
     * @pre Map points and descriptors must be aligned. Frame keypoints and
     * descriptor rows must also be aligned.
     * @post On success, updates the camera-to-world global pose and the inlier
     * statistics. On failure, the input pose and last successful statistics
     * are unchanged.
     * @warning Use the tracking getters as current observations only after
     * successful map-based pose estimation. A failed call does not clear
     * the previously stored inliers.
     */
    bool estimatePoseFromMap(FrameData& frame, const std::vector<cv::Point3f>& map,
        const cv::Mat& mapDescriptors);

    /**
     * @brief Returns the current-frame keypoint indices accepted as PnP inliers.
     * @return Read-only reference to the indices from the last successful
     * map-based pose estimate (DMatch::trainIdx).
     * @note Suitable for excluding already tracked keypoints during mapping.
     */
    const std::unordered_set<int>& getTrackedKeypointIndices() const;

    /**
     * @brief Returns the number of accepted 3D-2D inlier correspondences.
     * @return Inlier count of the last successful map-based pose estimate;
     * zero before the first successful estimate.
     */
    int getTrackedCount() const;

    /**
     * @brief Returns the map landmark indices accepted as PnP inliers.
     * @return Read-only reference to the inlier landmark indices from the last
     * successful map-based pose estimate (DMatch::queryIdx).
     * @warning These indices refer to the map ordering used for that estimate.
     * They must be consumed before culling or any other operation that
     * reorders or removes landmarks.
     */
    const std::vector<int>& getTrackedMapIndices() const;
};
