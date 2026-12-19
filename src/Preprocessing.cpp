#include "../include/Preprocessing.hpp"

Preprocessing::Preprocessing(const Camera& camera, cv::Size size)
{
	if (!camera.isCalibrated())
		throw std::logic_error("Camera is not calibrated");
	if (!(size.width > 0 && size.height > 0) ||  size.empty())
		throw std::invalid_argument("Size is not correct");

//cv::initUndistortRectifyMap(camera.getCameraMatrix(),camera.getDistCoeffs(), camera.getCameraMatrix(), )
}		


void Preprocessing::undistort(const FrameData& frame)
{
	//TODO
}
