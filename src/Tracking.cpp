#include "../include/Tracking.hpp"

void Tracking::matchFeatures(DoubleFrameData& doubleFrameData)
{
	doubleFrameData.matches.clear();
	const cv::Mat& previousDesc = doubleFrameData.previous->descriptors;
	const cv::Mat& currentDesc = doubleFrameData.current->descriptors;
	if (previousDesc.empty() || currentDesc.empty())
		return;

	const float ratioThresh = 0.70f;
	const auto passesRatioTest = [ratioThresh](const std::vector<cv::DMatch>& pair)
		{
			return pair.size() >= 2 && pair[0].distance < ratioThresh * pair[1].distance;
		};

	// Aller : previous -> current
	std::vector<std::vector<cv::DMatch>> forwardMatches;
	matcher->knnMatch(previousDesc, currentDesc, forwardMatches, 2);

	std::vector<cv::DMatch> candidates;
	cv::Mat candidateDesc; // ligne k = descripteur visé par candidates[k]
	for (const auto& pair : forwardMatches)
	{
		if (passesRatioTest(pair))
		{
			candidates.push_back(pair[0]);
			candidateDesc.push_back(currentDesc.row(pair[0].trainIdx));
		}
	}
	if (candidates.empty())
		return;

	// Retour : candidats de current -> previous
	std::vector<std::vector<cv::DMatch>> backwardMatches;
	matcher->knnMatch(candidateDesc, previousDesc, backwardMatches, 2);

	for (const auto& pair : backwardMatches)
	{
		if (!passesRatioTest(pair))
			continue;
		const cv::DMatch& candidate = candidates[pair[0].queryIdx];
		if (pair[0].trainIdx == candidate.queryIdx)
			doubleFrameData.matches.push_back(candidate);
	}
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
