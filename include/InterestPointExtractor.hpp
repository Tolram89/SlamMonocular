#pragma once
#include <opencv2/features2d.hpp>
#include "FrameData.hpp"

/**
 * @class InterestPointExtractor
 * @brief Extracts and spatially distributes ORB interest points and descriptors from a frame.
 *
 * Uses OpenCV's ORB detector to find keypoints, applies grid-based filtering to
 * ensure a uniform spatial distribution across the image, and computes binary
 * ORB descriptors for the retained keypoints.
 */
class InterestPointExtractor {
private:
    cv::Ptr<cv::ORB> orb;   ///< OpenCV ORB detector and descriptor extractor.
    const int gridCols;     ///< Number of horizontal cells in the filtering grid.
    const int gridRows;     ///< Number of vertical cells in the filtering grid.
    const int maxPerCell;   ///< Maximum number of keypoints retained per grid cell.

    /**
     * @brief Filters keypoints to enforce spatial distribution using a grid.
     *
     * Partitions keypoints into a gridCols x gridRows grid, sorts each cell
     * by descending keypoint response, and retains at most maxPerCell keypoints per cell.
     *
     * @param keypoints Input/output vector of detected 2D keypoints to filter.
     * @param imageSize Dimensions (width, height) of the source image.
     */
    void filterByGrid(std::vector<cv::KeyPoint>& keypoints, cv::Size imageSize);

public:
    /**
     * @brief Constructs an InterestPointExtractor instance.
     *
     * @param nfeatures Maximum number of features to detect with ORB (must be > 0).
     * @param gridCols Number of columns in the spatial filtering grid (must be > 0).
     * @param gridRows Number of rows in the spatial filtering grid (must be > 0).
     * @param maxPerCell Maximum number of keypoints kept per grid cell (must be > 0).
     * @throws std::invalid_argument If any parameter is less than or equal to 0.
     */
    explicit InterestPointExtractor(int nfeatures, int gridCols, int gridRows, int maxPerCell);

    /**
     * @brief Detects, filters, and computes ORB descriptors for the given frame.
     *
     * Populates @c frame.keypoints and @c frame.descriptors in place.
     *
     * @param frame FrameData object containing the input image and receiving extracted features.
     * @return @c true if at least one keypoint was extracted, @c false otherwise.
     * @throws std::invalid_argument If @c frame.image is empty.
     */
    bool extract(FrameData& frame);
};
