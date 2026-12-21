#include "../include/InterestPointExtractor.hpp"

InterestPointExtractor::InterestPointExtractor(int nfeatures)
{
	if (nfeatures <= 0)
		throw std::invalid_argument("nfeature has to be positive");
	orb = cv::ORB::create(nfeatures);
}

bool InterestPointExtractor::extract(FrameData& frame)
{
	if (frame.image.empty())
		throw std::invalid_argument("the frame is empty");
	if(!orb.empty())
		orb->detectAndCompute(frame.image, NULL, frame.keypoints, frame.descriptors);
	return !frame.keypoints.empty();
}
