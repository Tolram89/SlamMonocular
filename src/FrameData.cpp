#include "../include/FrameData.hpp"
#include <stdexcept>

FrameData::FrameData(int id, cv::Mat image, std::shared_ptr<const Camera> camera)
	:id(id), image(image.clone()), camera(std::move(camera)), globalPose(cv::Mat::eye(4, 4, CV_64F))
{
	if (this->image.empty())
		throw std::invalid_argument("Image is empty");
	if (!this->camera) {
		throw std::invalid_argument("Camera is null");
	}
}