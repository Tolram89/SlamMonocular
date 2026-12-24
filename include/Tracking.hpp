#pragma once
#include <opencv2/features2d.hpp>
#include "DoubleFrameData.hpp"

class Tracking {
private:
	cv::Ptr<cv::DescriptorMatcher> matcher;

	void matchFeatures(DoubleFrameData& doubleFrameData);
	bool estimateMotion(DoubleFrameData& doubleFrameData);
	bool isMotionValid(const std::vector<cv::Point2f>& pointsPrevious, const std::vector<cv::Point2f>& pointsCurrent);
public:
	Tracking();
	bool estimatePose(DoubleFrameData& doubleFrameData);

};