#include "../include/Mapping.hpp"

Mapping::Mapping()
{}

cv::Matx34d Mapping::computeProjection(const FrameData& frame)
{
	const cv::Mat worldToCamera = frame.globalPose.inv();
	const cv::Mat projection = frame.camera->getCameraMatrix() * worldToCamera.rowRange(0, 3);
	const cv::Matx34d result = projection;
	return result;
}

cv::Point3d Mapping::cameraCenter(const FrameData& frame)
{
	return { frame.globalPose.at<double>(0, 3),
		frame.globalPose.at<double>(1, 3),
		frame.globalPose.at<double>(2, 3) };
}

bool Mapping::hasEnoughParallax(const cv::Point3d& point,
	const cv::Point3d& center1, const cv::Point3d& center2)
{
	const cv::Point3d ray1 = point - center1;
	const cv::Point3d ray2 = point - center2;
	const double norms = cv::norm(ray1) * cv::norm(ray2);
	if (norms < 1e-12)
		return false;

	return ray1.dot(ray2) / norms < std::cos(kMinParallaxDeg * CV_PI / 180.0);
}

bool Mapping::isReprojectionValid(const cv::Point3d& point,
	const cv::Matx34d& projection, const cv::Point2d& pixel)
{
	const cv::Vec3d projected = projection * cv::Vec4d(point.x, point.y, point.z, 1.0);
	if (projected[2] <= 0.0)
		return false;

	const cv::Point2d reprojected(projected[0] / projected[2], projected[1] / projected[2]);
	return cv::norm(reprojected - pixel) <= kMaxReprojectionError;
}

bool Mapping::update(DoubleFrameData& doubleFrameData)
{
	if (isInitialized() || doubleFrameData.matches.empty())
		return false;

	const FrameData& previous = *doubleFrameData.previous;
	const FrameData& current = *doubleFrameData.current;

	std::vector<cv::Point2f> pointsPrevious;
	std::vector<cv::Point2f> pointsCurrent;
	for (const auto& match : doubleFrameData.matches)
	{
		pointsPrevious.push_back(previous.keypoints[match.queryIdx].pt);
		pointsCurrent.push_back(current.keypoints[match.trainIdx].pt);
	}

	const cv::Matx34d projectionPrevious = computeProjection(previous);
	const cv::Matx34d projectionCurrent = computeProjection(current);
	const cv::Point3d centerPrevious = cameraCenter(previous);
	const cv::Point3d centerCurrent = cameraCenter(current);

	cv::Mat points4D;
	cv::triangulatePoints(projectionPrevious, projectionCurrent,
		pointsPrevious, pointsCurrent, points4D);

	std::vector<cv::Point3f> points;
	cv::Mat descriptors;
	for (int c = 0; c < points4D.cols; ++c)
	{
		const float w = points4D.at<float>(3, c);
		if (std::abs(w) < 1e-6f)
			continue;

		const cv::Point3d point(
			points4D.at<float>(0, c) / w,
			points4D.at<float>(1, c) / w,
			points4D.at<float>(2, c) / w);

		if (hasEnoughParallax(point, centerPrevious, centerCurrent)
			&& isReprojectionValid(point, projectionPrevious, cv::Point2d(pointsPrevious[c]))
			&& isReprojectionValid(point, projectionCurrent, cv::Point2d(pointsCurrent[c])))
		{
			points.emplace_back(point);
			descriptors.push_back(current.descriptors.row(doubleFrameData.matches[c].trainIdx));
		}
	}

	if (points.size() < kMinInitialPoints)
		return false;

	map3D = std::move(points);
	descriptors3D = descriptors;
	return true;
}

bool Mapping::isInitialized() const
{
	return !map3D.empty();
}

const std::vector<cv::Point3f>& Mapping::getMap() const
{
	return map3D;
}

const cv::Mat& Mapping::getDescriptors() const
{
	return descriptors3D;
}