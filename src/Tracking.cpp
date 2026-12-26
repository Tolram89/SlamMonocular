#include "../include/Tracking.hpp"
#include <opencv2/calib3d.hpp>

void Tracking::matchFeatures(DoubleFrameData& doubleFrameData)
{
	doubleFrameData.matches = matchDescriptors(
		doubleFrameData.previous->descriptors, doubleFrameData.current->descriptors);
}

bool Tracking::estimateMotion(DoubleFrameData& doubleFrameData)
{
	std::vector<cv::Point2f> pointsPrevious;
	std::vector<cv::Point2f> pointsCurrent;
	for (const auto& match : doubleFrameData.matches)
	{
		pointsPrevious.push_back(doubleFrameData.previous->keypoints[match.queryIdx].pt);
		pointsCurrent.push_back(doubleFrameData.current->keypoints[match.trainIdx].pt);
	}

	if (pointsCurrent.size() < 30)
		return false;

	if (!isMotionValid(pointsPrevious, pointsCurrent))
		return false;

	cv::Mat mask;
	cv::Mat E = cv::findEssentialMat(pointsPrevious,
		pointsCurrent,
		doubleFrameData.current->camera->getCameraMatrix(),
		cv::RANSAC, 0.999, 1.0,
		mask);

	if (E.rows != 3 || E.cols != 3)
		return false;

	cv::Mat R, t;
	int inlierNumber = cv::recoverPose(E,
		pointsPrevious,
		pointsCurrent,
		doubleFrameData.current->camera->getCameraMatrix(),
		R,
		t,
		1000.0,
		mask);

	std::vector<cv::DMatch> temporaryMatches;
	for (std::size_t i = 0; i < doubleFrameData.matches.size(); ++i)
	{
		if (mask.at<uchar>(i) != 0)
		{
			temporaryMatches.push_back(doubleFrameData.matches.at(i));
		}
	}
	doubleFrameData.matches = std::move(temporaryMatches);

	if (inlierNumber < 30)
		return false;

	doubleFrameData.relativePose = cv::Mat::eye(4, 4, R.type());

	R.copyTo(doubleFrameData.relativePose(cv::Rect(0, 0, 3, 3)));
	t *= 0.05;
	t.copyTo(doubleFrameData.relativePose(cv::Rect(3, 0, 1, 3)));

	return true;
}

bool Tracking::isMotionValid(const std::vector<cv::Point2f>& pointsPrevious, const std::vector<cv::Point2f>& pointsCurrent)
{
	if (pointsCurrent.empty() || pointsPrevious.empty())
		return false;
	std::vector<float> distances;
	for (int i = 0; i < pointsCurrent.size(); ++i)
	{
		float distance = cv::norm(pointsCurrent[i] - pointsPrevious[i]);
		distances.push_back(distance);
	}
	auto mediane = distances.begin() + distances.size() / 2;
	std::nth_element(distances.begin(), mediane,  distances.end());
	if (*mediane > 2)
		return true;
	
	return false;
}

std::vector<cv::DMatch> Tracking::matchDescriptors(const cv::Mat& query, const cv::Mat& train)
{
	std::vector<cv::DMatch> result;
	if (query.empty() || train.empty())
		return result;

	const auto passesRatioTest = [](const std::vector<cv::DMatch>& pair)
		{
			return pair.size() >= 2 && pair[0].distance < 0.70f * pair[1].distance;
		};

	std::vector<std::vector<cv::DMatch>> forward, backward;
	matcher->knnMatch(query, train, forward, 2);

	std::vector<cv::DMatch> candidates;
	cv::Mat candidateDesc;
	for (const auto& pair : forward)
	{
		if (passesRatioTest(pair))
		{
			candidates.push_back(pair[0]);
			candidateDesc.push_back(train.row(pair[0].trainIdx));
		}
	}
	if (candidates.empty())
		return result;

	matcher->knnMatch(candidateDesc, query, backward, 2);
	for (const auto& pair : backward)
	{
		if (passesRatioTest(pair) && pair[0].trainIdx == candidates[pair[0].queryIdx].queryIdx)
			result.push_back(candidates[pair[0].queryIdx]);
	}
	return result;
}

Tracking::Tracking()
{
	matcher = cv::BFMatcher::create(cv::NORM_HAMMING);
}

bool Tracking::estimatePose(DoubleFrameData& doubleFrameData)
{
	doubleFrameData.current->globalPose = doubleFrameData.previous->globalPose.clone();
	if (!doubleFrameData.current->camera->isCalibrated())
		return false;
	matchFeatures(doubleFrameData);
	if (!estimateMotion(doubleFrameData))
		return false;

	doubleFrameData.current->globalPose = doubleFrameData.previous->globalPose * doubleFrameData.relativePose.inv();

	return true;
}

bool Tracking::estimatePoseFromMap(FrameData& frame, const std::vector<cv::Point3f>& map, const cv::Mat& mapDescriptors)
{
	if (!frame.camera->isCalibrated())
		return false;

	const auto matches = matchDescriptors(mapDescriptors, frame.descriptors);
	if (matches.size() < 30)
		return false;

	std::vector<cv::Point3f> points3D;
	std::vector<cv::Point2f> points2D;
	for (const auto& match : matches)
	{
		points3D.push_back(map[match.queryIdx]);
		points2D.push_back(frame.keypoints[match.trainIdx].pt);
	}

	cv::Mat rvec, tvec;
	std::vector<int> inliers;
	const bool found = cv::solvePnPRansac(points3D, points2D,
		frame.camera->getCameraMatrix(), cv::noArray(), // image déjà corrigée
		rvec, tvec, false, 100, 2.0f, 0.99, inliers);
	if (!found || inliers.size() < 30)
		return false;

	cv::Mat R;
	cv::Rodrigues(rvec, R);
	cv::Mat worldToCamera = cv::Mat::eye(4, 4, CV_64F);
	R.copyTo(worldToCamera(cv::Rect(0, 0, 3, 3)));
	tvec.copyTo(worldToCamera(cv::Rect(3, 0, 1, 3)));

	// Nouvelle matrice : évite d'écraser une pose partagée entre deux FrameData
	cv::Mat pose = worldToCamera.inv();
	frame.globalPose = pose;
	trackedCount = static_cast<int>(inliers.size());
	return true;
}

int Tracking::getTrackedCount() const
{
	return trackedCount;
}