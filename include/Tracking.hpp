#pragma once
#include <opencv2/features2d.hpp>
#include "DoubleFrameData.hpp"

/**
 * @class Tracking
 * @brief Estimates the relative and global camera pose between two consecutive frames.
 *
 * Matches ORB binary descriptors between the previous and current frames using
 * a Brute-Force Hamming matcher with Lowe's ratio test, validates sufficient
 * parallax via median displacement, and recovers the relative camera motion
 * from the Essential matrix using RANSAC.
 */
class Tracking {
private:
    cv::Ptr<cv::DescriptorMatcher> matcher; ///< Descriptor matcher (BFMatcher with Hamming norm).

    /**
     * @brief Matches ORB descriptors between @c previous and @c current frames.
     *
     * Clears @c doubleFrameData.matches, performs k-NN matching (k = 2), and
     * retains correspondences passing Lowe's ratio test (ratio = 0.70).
     *
     * @param doubleFrameData Frame pair containing input descriptors and receiving filtered matches.
     */
    void matchFeatures(DoubleFrameData& doubleFrameData);

    /**
     * @brief Estimates the relative pose (R, t) between matched frames.
     *
     * Checks minimum match count (30) and parallax validity, computes the
     * Essential matrix with RANSAC, and recovers rotation and unit translation
     * (scaled by a fixed factor of 0.05) into @c doubleFrameData.relativePose.
     *
     * @param doubleFrameData Frame pair containing keypoints, matches, and camera intrinsics.
     * @return @c true if a valid relative pose with sufficient inliers (>= 30) was estimated, @c false otherwise.
     */
    bool estimateMotion(DoubleFrameData& doubleFrameData);

    /**
     * @brief Checks whether the camera motion between two sets of matched points is significant.
     *
     * Computes the median Euclidean displacement in pixels between corresponding
     * keypoints and rejects near-static frames (median <= 2 px).
     *
     * @param pointsPrevious 2D keypoint coordinates in the previous frame.
     * @param pointsCurrent Corresponding 2D keypoint coordinates in the current frame.
     * @return @c true if the median displacement is strictly greater than 2 pixels, @c false otherwise.
     */
    bool isMotionValid(const std::vector<cv::Point2f>& pointsPrevious,
        const std::vector<cv::Point2f>& pointsCurrent);

    std::vector<cv::DMatch> matchDescriptors(const cv::Mat& query, const cv::Mat& train);

public:
    /**
     * @brief Constructs a Tracking instance with a Hamming-distance Brute-Force matcher.
     */
    Tracking();

    /**
     * @brief Estimates and updates the global pose of the current frame.
     *
     * Initializes @c current->globalPose to @c previous->globalPose. If the camera
     * is calibrated, feature matching succeeds, and relative motion estimation is
     * valid, updates @c current->globalPose using the inverse relative transformation.
     *
     * @param doubleFrameData Frame pair holding previous/current frames, matches, and relative pose.
     * @return @c true if pose estimation succeeded and @c current->globalPose was updated, @c false otherwise.
     */
    bool estimatePose(DoubleFrameData& doubleFrameData);

    bool estimatePoseFromMap(FrameData& frame, const std::vector<cv::Point3f>& map,
        const cv::Mat& mapDescriptors);
};
