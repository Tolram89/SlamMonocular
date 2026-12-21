#include "../include/InterestPointExtractor.hpp"

InterestPointExtractor::InterestPointExtractor(int nfeatures)
{
	if (nfeatures <= 0)
		throw std::invalid_argument("nfeature has to be positive");
	orb = cv::ORB::create(nfeatures);
}

bool InterestPointExtractor::extract(FrameData& frame)
{
	if(frame.image.empty())
	
	return false;
}
