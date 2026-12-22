#include "../include/InterestPointExtractor.hpp"

InterestPointExtractor::InterestPointExtractor(int nfeatures)
{
	if (nfeatures <= 0)
		throw std::invalid_argument("nfeature has to be positive");
	orb = cv::ORB::create(nfeatures);

	orb->setFastThreshold(10);
}

bool InterestPointExtractor::extract(FrameData& frame)
{
	if (frame.image.empty())
		throw std::invalid_argument("the frame is empty");
	if(!orb.empty())
		orb->detectAndCompute(frame.image, cv::noArray(), frame.keypoints, frame.descriptors);
	return !frame.keypoints.empty();
}
