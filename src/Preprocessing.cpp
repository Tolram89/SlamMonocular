#include "../include/Preprocessing.hpp"

Preprocessing::Preprocessing(const Camera& camera, cv::Size size)
{
	if (!camera.isCalibrated())
		throw std::logic_error("Camera is not calibrated");
	if (!(size.width > 0 && size.height > 0) || size.empty())
		throw std::invalid_argument("Size is not correct");

	cv::initUndistortRectifyMap(
		camera.getCameraMatrix(),
		camera.getDistCoeffs(),
		cv::Mat(),
		camera.getCameraMatrix(),
		size,
		CV_16SC2,
		mapX,
		mapY);

	if (mapX.empty() || mapY.empty())
		throw std::runtime_error("MapX and MapY are empty");
}


void Preprocessing::undistort(FrameData& frame)
{
	if (frame.image.empty())
		throw std::invalid_argument("frame can't be empty");
	if (frame.image.size() != mapX.size())
		throw std::invalid_argument("Size between the map and the frame size don't correspond");

	cv::remap(frame.image, frame.image, mapX, mapY, cv::INTER_LINEAR);
}
