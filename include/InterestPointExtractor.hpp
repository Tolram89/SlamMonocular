#pragma once
#include <opencv2/features2d.hpp>
#include "FrameData.hpp"

class InterestPointExtractor {
private:
	cv::Ptr<cv::ORB> orb;
	const int gridCols;
	const int gridRows;
	const int maxPerCell;

	void filterByGrid(std::vector<cv::KeyPoint>& keypoints, cv::Size imageSize);
public:
	explicit InterestPointExtractor(int nfeatures, int gridCols, int gridRows, int maxPerCell);
	bool extract(FrameData& frame);
};