#pragma once
#include <opencv2/features2d.hpp>
#include "FrameData.hpp"

class InterestPointExtractor {
private:
	cv::Ptr<cv::ORB> orb;
public:
	explicit InterestPointExtractor(int nfeatures);
	bool extract(FrameData& frame);

};