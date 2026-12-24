#pragma once
#include <opencv2/features2d.hpp>
#include "DoubleFrameData.hpp"

class Tracking {
private:
	cv::Ptr<cv::DescriptorMatcher> matcher;

	void matchFeatures(DoubleFrameData& doubleFrameData);
	bool estimateMotion(DoubleFrameData& doubleFrameData);
	bool isMotionValid();
public:
	Tracking();
	bool estimatePose(DoubleFrameData& doubleFrameData);

};