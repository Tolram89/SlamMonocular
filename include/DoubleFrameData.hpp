/**
 * @file DoubleFrameData.hpp
 * @brief Declaration of the frame-pair data transfer object for tracking and mapping.
 */

#pragma once
#include "FrameData.hpp"
#include <memory>
#include <vector>
#include <opencv2/opencv.hpp>

 /**
  * @struct DoubleFrameData
  * @brief Data Transfer Object (DTO) grouping a reference frame and a current frame.
  *
  * Holds a read-only reference to an earlier frame and a mutable reference to
  * the current frame, together with inter-frame feature matches and relative
  * camera motion. The two frames need not be consecutive: the earlier frame
  * may be a retained reference or keyframe.
  *
  * @note A match's queryIdx refers to the reference frame and its trainIdx
  * refers to the current frame.
  */
struct DoubleFrameData {
	std::shared_ptr<const FrameData> previous; ///< Read-only reference frame data.
	std::shared_ptr<FrameData> current;        ///< Mutable current frame data updated during processing.
	std::vector<cv::DMatch> matches;           ///< 2D-2D feature matches from previous to current.
	cv::Mat relativePose;                      ///< Relative SE(3) transformation from reference-camera to current-camera coordinates, set by successful two-view tracking.

	/**
	 * @brief Constructs a pair from two distinct frame objects.
	 * @param previous Shared read-only reference to the earlier frame.
	 * @param current Shared mutable reference to the current frame.
	 * @throws std::runtime_error If either pointer is null or both point to the same frame.
	 * @note The constructor shares the frame objects without copying their
	 * images. Matches and relativePose are initially empty.
	 */
	DoubleFrameData(std::shared_ptr<const FrameData> previous, std::shared_ptr<FrameData> current);
};
