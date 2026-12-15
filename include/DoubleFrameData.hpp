/**
 * @file DoubleFrameData.hpp
 * @brief Declaration of the DoubleFrameData data transfer object for consecutive frames.
 */

#pragma once
#include "FrameData.hpp"
#include <memory>
#include <vector>
#include <opencv2/opencv.hpp>

 /**
  * @struct DoubleFrameData
  * @brief Data Transfer Object (DTO) grouping two consecutive frames for tracking and mapping.
  *
  * Holds a read-only reference to the previous frame and a mutable reference to the
  * current frame (for t >= 1), along with inter-frame feature matches and estimated
  * relative motion.
  */
struct DoubleFrameData {
	std::shared_ptr<const FrameData> previous; ///< Read-only previous frame data.
	std::shared_ptr<FrameData> current;        ///< Mutable current frame data updated during processing.
	std::vector<cv::DMatch> matches;           ///< Feature matches between previous and current frames.
	cv::Mat relativePose;                      ///< Estimated relative SE(3) transformation from previous to current.

	/**
	 * @brief Constructs a DoubleFrameData pair from two consecutive frames.
	 * @param previous Shared read-only reference to the earlier frame.
	 * @param current Shared mutable reference to the current frame.
	 */
	DoubleFrameData(std::shared_ptr<const FrameData> previous, std::shared_ptr<FrameData> current);
};