/**
 * @file FrameData.hpp
 * @brief Declaration of the single-frame data transfer object.
 */

#pragma once
#include "Camera.hpp"
#include <memory>
#include <vector>
#include <opencv2/opencv.hpp>

 /**
  * @struct FrameData
  * @brief Data Transfer Object (DTO) holding data associated with a single video frame.
  *
  * Contains the image, extracted 2D keypoints, ORB descriptors, global camera
  * pose and shared camera model. Inter-frame matches are stored in DoubleFrameData.
  */
struct FrameData {
    int id;                                       ///< Unique sequential frame identifier.
    cv::Mat image;                                ///< Raw or preprocessed image, copied at construction.
    std::vector<cv::KeyPoint> keypoints;          ///< Extracted 2D interest points in pixel coordinates.
    cv::Mat descriptors;                          ///< ORB descriptors, one row per keypoint in the same order.
    cv::Mat globalPose;                           ///< 4x4 camera-to-world SE(3) transformation (T_wc), in map units.
    std::shared_ptr<const Camera> camera;         ///< Shared read-only reference to the camera model.

    /**
     * @brief Constructs a FrameData instance with an independent image buffer and identity pose.
     *
     * Clones the supplied image to avoid sharing its pixel buffer with the
     * caller, which may reuse that buffer for subsequent video frames.
     * Initializes globalPose to a 4x4 identity matrix of type CV_64F.
     *
     * @param id Sequential frame index.
     * @param image Input BGR or grayscale image matrix.
     * @param camera Shared reference to the camera model.
     * @throws std::invalid_argument If the image is empty or the camera is null.
     * @note The constructor clones the image; copying an existing FrameData
     * with the default copy operations does not perform an additional deep copy.
     */
    FrameData(int id, cv::Mat image, std::shared_ptr<const Camera> camera);
};
