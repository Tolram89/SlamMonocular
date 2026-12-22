#include "../include/VideoStream.hpp"

VideoStream::VideoStream(const std::string& path)
	:videoCapture(cv::VideoCapture(path))
{
	if(!isOpened())
		throw std::runtime_error("Couldn't open the file");
}

VideoStream::VideoStream(int deviceId)
	:videoCapture(cv::VideoCapture(deviceId))
{
	if (!isOpened())
		throw std::runtime_error("Couldn't use the device");
}

bool VideoStream::read(cv::Mat& out)
{
	videoCapture.read(out);
	return !out.empty();
}

bool VideoStream::isOpened() const
{
	return videoCapture.isOpened();

}

cv::Size VideoStream::getFrameSize() const
{
	if (!isOpened())
		throw std::runtime_error("device must be opened");
	int width = static_cast<int>(videoCapture.get(cv::CAP_PROP_FRAME_WIDTH));
	int height = static_cast<int>(videoCapture.get(cv::CAP_PROP_FRAME_HEIGHT));
	return cv::Size(width, height);
}


