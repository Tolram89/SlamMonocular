#pragma once
#include <opencv2/core/mat.hpp>
#include "Camera.hpp"
#include "FrameData.hpp"

/**
 * @class Preprocessing
 * @brief Precomputes and applies geometric distortion correction to camera frames.
 *
 * Initializes undistortion/rectification lookup maps once at construction time
 * using OpenCV's fixed-point map format (`CV_16SC2`), avoiding repeated map
 * generation per frame in the SLAM pipeline.
 */
class Preprocessing {
private:
	cv::Mat mapX; ///< Precomputed horizontal remap table (`CV_16SC2`).
	cv::Mat mapY; ///< Precomputed vertical remap table (`CV_16SC2`).

public:
	/**
	 * @brief Constructs the preprocessing stage and builds undistortion maps.
	 *
	 * @param camera Calibrated camera providing intrinsics and distortion coefficients.
	 * @param size Target image dimensions (`width > 0` and `height > 0`).
	 * @throws std::logic_error If @p camera is not calibrated.
	 * @throws std::invalid_argument If @p size is empty or has non-positive dimensions.
	 * @throws std::runtime_error If generated remap tables are empty.
	 */
	Preprocessing(const Camera& camera, cv::Size size);

	/**
	 * @brief Undistorts a frame in place using OpenCV remap.
	 *
	 * @param frame Frame container whose `image` buffer is modified in place.
	 * @throws std::invalid_argument If `frame.image` is empty or its size does not match the maps.
	 */
	void undistort(FrameData& frame);
};
