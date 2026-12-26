#include "../include/Mapping.hpp"

Mapping::Mapping()
{}

bool Mapping::update(DoubleFrameData& doubleFrameData)
{
	std::vector<cv::Point2f> pointsPrevious;
	std::vector<cv::Point2f> pointsCurrent;
	for (const auto& match : doubleFrameData.matches)
	{
		pointsPrevious.push_back(doubleFrameData.previous->keypoints[match.queryIdx].pt);
		pointsCurrent.push_back(doubleFrameData.current->keypoints[match.trainIdx].pt);
	}

	cv::Mat projection1 = doubleFrameData.previous->camera->getCameraMatrix() * cv::Mat(doubleFrameData.previous->globalPose.inv()).rowRange(0, 3);
	cv::Mat projection2 = doubleFrameData.current->camera->getCameraMatrix() * cv::Mat(doubleFrameData.current->globalPose.inv()).rowRange(0, 3);
	cv::Mat points4D;
	cv::triangulatePoints(projection1, projection2, pointsPrevious, pointsCurrent, points4D);

	const float* row0 = points4D.ptr<float>(0);
	const float* row1 = points4D.ptr<float>(1);
	const float* row2 = points4D.ptr<float>(2);
	const float* row3 = points4D.ptr<float>(3);

	for (int c = 0; c < points4D.cols; ++c) {
		float x = row0[c];
		float y = row1[c];
		float z = row2[c];
		float w = row3[c];
		map3D.push_back(cv::Point3f(x/w, y/w, z/w));
	}

	return true;
}

const std::vector<cv::Point3f>& Mapping::getMap() const
{
	return map3D;
}
