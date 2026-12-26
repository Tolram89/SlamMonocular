#include "../include/Mapping.hpp"

Mapping::Mapping()
{}

bool Mapping::update(DoubleFrameData& doubleFrameData)
{
	if (doubleFrameData.matches.empty())
		return false;
	bool newPoint = false;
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

	const cv::Mat& posePrev = doubleFrameData.previous->globalPose;
	cv::Point3f camCenterPrev(
		posePrev.at<double>(0, 3),
		posePrev.at<double>(1, 3),
		posePrev.at<double>(2, 3)
	);
	const cv::Mat& poseCur = doubleFrameData.current->globalPose;
	cv::Point3f camCenterCur(
		poseCur.at<double>(0, 3),
		poseCur.at<double>(1, 3),
		poseCur.at<double>(2, 3)
	);
	for (int c = 0; c < points4D.cols; ++c) {
		float x = row0[c];
		float y = row1[c];
		float z = row2[c];
		float w = row3[c];
		if (std::abs(w) < 1e-6f)
			continue;
		
		cv::Point3f candidate(x / w, y / w, z / w);
		cv::Vec3f rayPrevious = candidate - camCenterPrev;
		cv::Vec3f rayCurrent = candidate - camCenterCur;

		float dotProduct = rayPrevious.dot(rayCurrent);
		float normPrev = cv::norm(rayPrevious);
		float normCurr = cv::norm(rayCurrent);

		if (normPrev < 1e-6f || normCurr < 1e-6f) {
			continue;
		}


		float cosTheta = dotProduct / (normPrev * normCurr);
		cosTheta = std::clamp(cosTheta, -1.0f, 1.0f);

		float angleRad = std::acos(cosTheta);
		float angleDeg = angleRad * (180.0f / static_cast<float>(CV_PI));
		if (angleDeg > 1)
		{
			map3D.push_back(candidate);
			newPoint = true;
		}
	}
	
	return newPoint;
}

const std::vector<cv::Point3f>& Mapping::getMap() const
{
	return map3D;
}
